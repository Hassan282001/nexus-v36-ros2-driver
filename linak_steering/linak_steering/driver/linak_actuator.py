"""One LINAK LA-series CANopen actuator: steering (nodes 5-8) or frame height "lift" (9-12).

Pure Python, no ROS. Behaviour of the old linak_node.cpp / linak_driver.cpp with
the frame layout and test findings of V1:

START
  1. NMT Start for this node only.
  2. consumer heartbeat 0x1016/1 = (69 << 16) | 500 ms: the actuator stops by itself
     if the PC's heartbeat 0x745 stops for 500 ms (old 200 ms; V1 found 500 needed).
  3. status PDO every 250 ms even when nothing changes: 0x1800/5 = 250 (V1).
  4. CLEAR ERROR, then STOP (V1: the STOP releases the actuator's power-on block).
  The actuator's stored settings (current limits ...) are not changed (as V1).

FRAMES
  status PDO 0x180 + node: position U16 (0.1 mm) bytes 0-1, current byte 2,
                           status flags byte 3, error code byte 4
  command PDO 0x200 + node: position U16, current, speed, soft start, soft stop

ERRORS (old linak_node.cpp error_code_callback / status_flags_callback)
  error code 1 "need stop command" -> answered with STOP (not a fault)
  any other error code, over-current flag, EMCY or "position lost" -> FAULT:
  the actuator gets no new targets until ~/reset_faults.
"""

import threading
import time

from . import canopen as co
from .config import LINAK_MASTER_NODE_ID
from .conversions import LINAK_CLEAR_ERROR, LINAK_POSITION_LOST, LINAK_STOP, linak_code_to_mm, \
    linak_command_payload, steering_mm_to_rad
from .sdo_client import SdoClient, SdoError

CONSUMER_TIMEOUT_MS = 500      # LINAK 0x1016/1 heartbeat timeout (V1 value)
STATUS_PDO_PERIOD_MS = 250     # LINAK 0x1800/5 (V1)
FEEDBACK_TIMEOUT_S = 1.0       # no status PDO this long = COMM_LOST

# error codes, status byte 4 (old linak_state.cpp:36-85)
ERROR_TEXT = {
    0: "no error", 1: "needs a STOP command", 2: "hall sensor error", 3: "over-voltage",
    4: "under-voltage (is the actuator's 48 V power on?)",
    5: "failed to keep the heartbeat", 6: "end-of-stroke error", 7: "temperature error",
    8: "heartbeat error (PC heartbeat 0x745 missing or late)", 9: "power supply (SMPS) error",
    10: "current measurement error", 254: "internal fault", 255: "external fault",
}
FLAG_OVER_CURRENT = 0x04       # status byte 3 bit 2 (old linak_state.cpp:7-28)

OFFLINE, STARTING, READY, FAULT, RESET, COMM_LOST, ERROR = (
    "OFFLINE", "STARTING", "READY", "FAULT", "RESET", "COMM_LOST", "ERROR")


class LinakActuator:
    """State, target and feedback of one LINAK actuator."""

    def __init__(self, name, node, can_if, log, polarity=1, offset_rad=0.0):
        """polarity/offset: steering only (mm <-> angle conversion)."""
        self.name = name
        self.node = node
        self.polarity = polarity
        self.offset_rad = offset_rad
        self.can_if = can_if
        self._log_fn = log
        self.sdo = SdoClient(can_if, node)
        self.state = OFFLINE
        self.last_error = ""
        self.started = False
        self.position_mm = None
        self.error_code = None
        self.flags = 0
        self.last_feedback = None
        self.target_code = None            # position target in 0.1 mm, None = no target
        self.target_speed = 0xFB
        self.state_before_loss = OFFLINE
        self._lock = threading.Lock()
        can_if.add_handler(co.linak_status_cob_id(node), self._on_status)
        can_if.add_handler(co.emcy_cob_id(node), self._on_emcy)
        can_if.add_handler(co.heartbeat_cob_id(node), self._on_heartbeat)

    def log(self, level, text):
        self._log_fn(level, f"[{self.name} node {self.node}] {text}")

    def set_state(self, state, reason="", only_from=None):
        """Change state (only if the current state is in ``only_from``, when given)."""
        with self._lock:
            if state == self.state or (only_from is not None and self.state not in only_from):
                return
            old, self.state = self.state, state
        level = "error" if state in (FAULT, RESET, COMM_LOST, ERROR) else "info"
        self.log(level, f"{old} -> {state}" + (f": {reason}" if reason else ""))

    def _fault(self, text):
        self.last_error = text
        self.target_code = None
        if self.started:
            self.set_state(FAULT, text)

    def angle_rad(self):
        """Steering angle feedback (rad, + = left), or None."""
        if self.position_mm is None:
            return None
        return steering_mm_to_rad(self.position_mm, self.polarity, self.offset_rad)

    def send_code(self, code):
        """Send a special code (CLEAR ERROR / STOP) once."""
        self.can_if.send(co.command_cob_id(self.node), linak_command_payload(code))

    # ------------------------------------------------------------------ receive handlers
    def _on_status(self, msg):
        if len(msg.data) < 5:
            return
        code, flags, error = msg.data[0] | (msg.data[1] << 8), msg.data[3], msg.data[4]
        self.last_feedback = time.monotonic()
        if self.state == COMM_LOST and self.started:
            if self.state_before_loss == FAULT:          # a fault stays a fault until reset_faults
                self.set_state(FAULT, "status PDOs are back, still in fault: " + self.last_error)
            else:
                self.set_state(READY, "status PDOs are back")
        self.position_mm = linak_code_to_mm(code)
        if code == LINAK_POSITION_LOST and self.state != FAULT:
            self._fault("position lost (0xFE00): the actuator needs service")
        if flags & FLAG_OVER_CURRENT and not self.flags & FLAG_OVER_CURRENT:
            self._fault("over-current flag set")
        self.flags = flags
        if error != self.error_code:
            self.error_code = error
            if error == 1:
                self.log("info", "asks for a STOP command (error code 1): sending STOP")
                self.target_code = None
                self.send_code(LINAK_STOP)
            elif error != 0:
                self._fault(f"error code {error}: {ERROR_TEXT.get(error, 'unknown')}")

    def _on_emcy(self, msg):
        emcy = co.parse_emcy(msg.data)
        if emcy.is_reset:
            return
        # old linak_node.cpp:46-78: log, send CLEAR ERROR, stop using the actuator
        self.send_code(LINAK_CLEAR_ERROR)
        self._fault(f"EMCY 0x{emcy.error_code:04X} [raw {bytes(msg.data).hex(' ').upper()}]")

    def _on_heartbeat(self, msg):
        if msg.data and (msg.data[0] & 0x7F) == 0 and self.started:
            # boot-up frame: the actuator restarted and forgot its heartbeat setting
            self.started = False
            self.target_code = None
            self.last_error = "the actuator restarted (boot-up frame)"
            self.set_state(RESET, self.last_error)

    # ------------------------------------------------------------------ start / clear / stop
    def start(self):
        """Start steps 1-4. Returns True when READY."""
        self.started = False
        self.target_code = None
        self.state_before_loss = OFFLINE
        self.set_state(STARTING)
        self.can_if.send(*co.nmt_start_frame(self.node))
        try:
            self.sdo.write(0x1016, 1, "<I", (LINAK_MASTER_NODE_ID << 16) | CONSUMER_TIMEOUT_MS)
        except SdoError as exc:
            self.last_error = f"heartbeat setting 0x1016/1 failed (actuator powered?): {exc}"
            self.set_state(ERROR, self.last_error)
            return False
        try:
            self.sdo.write(0x1800, 5, "<H", STATUS_PDO_PERIOD_MS)
        except SdoError as exc:
            self.log("warning", f"0x1800/5 write failed (continuing): {exc}")
        try:   # read only: the old code wrote 10 A here (linak_node.cpp:121-138), V1 and this driver do not
            limits = [self.sdo.read_uint(0x4000, k) * 0.25 for k in (1, 2)]     # 0.25 A per bit (LINAK EDS)
            self.log("info", f"stored current limits: out {limits[0]:.1f} A, in {limits[1]:.1f} A (old system: 10 A)")
        except SdoError:
            pass
        self.error_code = None
        self.send_code(LINAK_CLEAR_ERROR)
        time.sleep(0.05)
        self.send_code(LINAK_STOP)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not (self.position_mm is not None and self.error_code == 0):
            time.sleep(0.02)
        self.started = True
        if self.last_feedback is None:
            self.last_error = "no status PDO after start (is the actuator powered?)"
            self.set_state(COMM_LOST, self.last_error)
            return False
        if self.error_code not in (0, 1, None):
            self._fault(f"error code {self.error_code}: {ERROR_TEXT.get(self.error_code, 'unknown')}")
            return False
        if self.flags & FLAG_OVER_CURRENT:
            self._fault("over-current flag set")
            return False
        self.last_error = ""
        self.set_state(READY, f"at {self.position_mm} mm")
        return True

    def clear_errors(self):
        """CLEAR ERROR then STOP (V1 /linak/clear_errors)."""
        self.target_code = None
        self.send_code(LINAK_CLEAR_ERROR)
        time.sleep(0.05)
        self.send_code(LINAK_STOP)
        time.sleep(0.3)                                   # let a status PDO arrive
        if self.error_code in (0, 1, None) and self.position_mm is not None and not self.flags & FLAG_OVER_CURRENT:
            self.last_error = ""
            self.set_state(READY, "errors cleared", only_from=(FAULT,))

    def stop(self):
        """Stop where it is and forget the target."""
        self.target_code = None
        if self.started:
            self.send_code(LINAK_STOP)

    # ------------------------------------------------------------------ control loop
    def command_pdo(self):
        """Command PDO for this cycle, or None (no target or not READY)."""
        if self.state != READY or self.target_code is None:
            return None
        return linak_command_payload(self.target_code, self.target_speed)

    def supervise(self, now):
        if self.started and self.state in (READY, FAULT, STARTING) and (
                self.last_feedback is None or now - self.last_feedback > FEEDBACK_TIMEOUT_S):
            self.target_code = None
            self.state_before_loss = self.state
            if self.state != FAULT:
                self.last_error = f"no status PDO for {FEEDBACK_TIMEOUT_S:.0f} s"
            self.set_state(COMM_LOST, f"no status PDO for {FEEDBACK_TIMEOUT_S:.0f} s")

    def status(self, now):
        age = None if self.last_feedback is None else round(now - self.last_feedback, 2)
        return {"device": self.name, "node": self.node, "state": self.state,
                "position_mm": self.position_mm,
                "target_mm": None if self.target_code is None else self.target_code / 10.0,
                "error_code": self.error_code, "feedback_age_s": age, "last_error": self.last_error}
