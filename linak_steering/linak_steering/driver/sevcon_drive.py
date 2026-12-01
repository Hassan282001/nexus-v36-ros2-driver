"""One Sevcon Gen4 wheel drive (pure Python, no ROS).

What this class does, step by step (old ROS 1 code in brackets):

START (when the driver starts, and again after the drive reboots)
  1. log in: read 0x5000/1; below 4 -> write the password to 0x5000/2      [sevcon_node.cpp:22-32]
     A Sevcon refuses protected writes (e.g. the brake output) without it.
  2. make safe: read the status. If the drive is still switched on (the last run ended without
     switching off: crash, power loss of the PC): speed 0x60FF = 0 and wait until the wheel stops.
     Then brake output 0x6C11/2 = 0 (not while in fault: written after the fault reset), then
     control word 0x000D if it was on. Neither the old code nor V1 did this.
  3. producer heartbeat 0x1017 = 500 ms, so we notice a dead drive           [heartbeat_consumer.cpp]
     (+ optional watchdog 0x1016/1 on the PC heartbeat, read back to check it took)
     NMT Start for THIS node only (V1 broadcast it to every node)            [sevcon_node.cpp:48]
  4. check mode 0x6061 = 3 (profile velocity). 0x6060 is never written.     [README 7]
  5. check the stored command PDO layout (read only) -> speed by PDO or SDO
  6. max acceleration 0x6083 = 500                                          [sevcon_node.cpp:84-85]
  Now READY: power stage off, brake on.

ENABLE (the Options button / ~/enable service)
  7. capacitor: read 0x6079 and 0x5821. Already charged -> nothing to do.
     Not charged -> 0x5180 = 1 (precharge) and wait, max 5 s              [sevcon_driver.cpp:60-94]
  8. brake: 0x6C11/2 = 0x1800 (24 V on output 2 releases the spring brake). Written every
     time, never "remembered" (V1 cached it and stopped sending it: the brake bug)  [sevcon_node.cpp:63-67]
  9. CiA 402 switch-on: control word 0x0006 -> 0x0007 -> 0x000F, max 12 s per step;
     a fault is reset first with 0x0080                                     [DS402_node.cpp, state.cpp]
  Now ENABLED: the drive follows the target speed.

DRIVE: every 50 ms the control loop sends the command PDO (control word, speed, torque).
DISABLE: speed 0, brake output 0 V, control word 0x000D. Old disable: 0x000D only [DS402_driver.cpp:31-68];
         the brake first is new (V1 applied it on exit)

A started drive must stay NMT OPERATIONAL (heartbeat state 05). If it reports PRE-OPERATIONAL or
STOPPED it ignores command PDOs (it would keep its last speed), so that is treated as a FAULT.

Receive handlers (called by the CAN receive thread, never wait): heartbeat,
EMCY (fault reports, decoded with the Sevcon fault table), status PDO 0x280+id,
speed PDO 0x480+id. If those PDOs do not arrive, status and speed are read by SDO.
"""

import threading
import time

from . import canopen as co
from .config import LINAK_MASTER_NODE_ID
from .conversions import rpm_to_wheel_rad_s, sevcon_command_payload, wheel_rad_s_to_rpm
from .sdo_client import SdoAbortError, SdoClient, SdoError, SdoTimeoutError
from .sevcon_faults import sevcon_fault_text

# ---- fixed values from the old system (Sevcon_README_v3.md section in brackets) ------
REQUIRED_ACCESS_LEVEL = 4        # [2] login must reach level 4
HEARTBEAT_PRODUCER_MS = 500      # [5] written to 0x1017
HEARTBEAT_TIMEOUT_S = 2.0        # no heartbeat this long = COMM_LOST (old 6 s: too slow while driving)
PROFILE_VELOCITY_MODE = 3        # [7] expected in 0x6061
MAX_ACCELERATION = 500           # [5] written to 0x6083
MAX_TORQUE = 1000                # [6.3] bytes 6-7 of the command PDO
PRECHARGE_TIMEOUT_S = 5.0        # [5] old limit
BRAKE_RELEASE_VALUE = 0x1800     # [5] 24 V x 256 (unit 1/256 V)
STEP_TIMEOUT_S = 12.0            # [7] old wait per CiA 402 step
DISABLE_TIMEOUT_S = 3.0
SAFE_START_STOP_WAIT_S = 4.0     # make-safe at start: max wait for a turning wheel to stop
STOPPED_RPM = 30                 # motor rpm counted as stopped (0.02 rad/s at the wheel)
MAX_MOTOR_RPM = 2500             # V1 safety cap (steer_node.py:117)
STATUS_STALE_S = 0.3             # no status/speed PDO this long -> read it by SDO
SDO_SPEED_REFRESH_S = 0.5        # SDO speed method: re-send the speed at least this often

# objects (README 16)
OBJ_ACCESS = 0x5000            # sub 1 access level, sub 2 password
OBJ_HEARTBEAT = 0x1017
OBJ_CONTROLWORD = 0x6040
OBJ_STATUSWORD = 0x6041
OBJ_MODE_DISPLAY = 0x6061
OBJ_VELOCITY = 0x606C
OBJ_TARGET_SPEED = 0x60FF
OBJ_MAX_ACCEL = 0x6083
OBJ_PRECHARGE = 0x5180         # write 1 = start precharge
OBJ_CAP_VOLTAGE = 0x6079       # capacitor voltage, 1/16 V
OBJ_MIN_PRECHARGE = 0x5821     # minimum precharge voltage, 1/16 V
OBJ_ANALOG_OUT = 0x6C11        # sub 2 = output 2 = brake
OBJ_FAULT_LIST = 0x5300        # sub 1 count, sub 2 select, sub 3 fault ID

# Read-only checks at start-up: settings in a drive that can break the bus (README 10/11)
DIAGNOSTIC_OBJECTS = (
    (0x5800, 0, "1 = the drive acts as CANopen master", lambda v: v == 1),
    (0x1005, 0, "bit 30 = the drive sends SYNC (two SYNC senders)", lambda v: bool(v & 0x40000000)),
    (0x5902, 0, "non-zero = the drive faults when command PDOs stop", lambda v: v != 0),
)
SEVCON_NODE_IDS = (1, 2, 3, 4)   # their heartbeat comes every HEARTBEAT_PRODUCER_MS (0x1017, set at start)

# drive states
OFFLINE = "OFFLINE"        # not started / no answer yet
STARTING = "STARTING"      # steps 1-6 running
READY = "READY"            # communication up, power stage off, brake on
ENABLING = "ENABLING"      # steps 7-9 running
ENABLED = "ENABLED"        # Operation enabled: follows the speed command
FAULT = "FAULT"            # drive fault, refused step, or dropped out of Operation enabled
RESET = "RESET"            # the drive rebooted (boot-up frame): login lost, will be restarted
COMM_LOST = "COMM_LOST"    # heartbeat missing
ERROR = "ERROR"            # start-up failed (no reply, login refused, wrong mode)


class DriveStepError(Exception):
    """A start/enable step failed; the message says which and why."""


class Cancelled(DriveStepError):
    """An enable step was stopped on purpose (STOP pressed or the driver shutting down)."""


class SevconDrive:
    """State, commands and feedback of one Sevcon drive."""

    def __init__(self, wheel, node, direction, gear_ratio, cfg, can_if, log):
        self.wheel = wheel
        self.node = node
        self.direction = direction
        self.gear_ratio = gear_ratio
        self.cfg = cfg
        self.can_if = can_if
        self._log_fn = log
        self.name = f"sevcon_{wheel}"
        self.sdo = SdoClient(can_if, node)
        self._lock = threading.Lock()
        self.state = OFFLINE
        self.last_error = ""
        self.started = False             # steps 1-6 done since the last boot
        self.nmt_state = None
        self.last_heartbeat = None
        self.controlword = co.CW_DISABLE_VOLTAGE
        self.statusword = None
        self.status_time = None
        self.target_rad_s = 0.0          # set by the driver from the ROS topic
        self.target_rpm = 0              # what is actually sent
        self.velocity_rpm = None
        self.velocity_time = None
        self.access_level = None
        self.capacitor_v = None
        self.brake_released = False
        self.watchdog_ok = None          # True/False once sevcon_watchdog_ms > 0 was applied
        self.speed_method = "pdo"        # decided in check_command_pdo()
        self.feedback_pdos = {"status": True, "speed": True}   # checked in check_feedback_pdos()
        self.active_faults = []
        self.last_emcy = ""
        self._sdo_speed_sent = (None, 0.0)
        self._state_before_loss = OFFLINE
        # Set by the driver: returns True when a running enable must stop (STOP / shutdown).
        self.cancel_requested = lambda: False
        can_if.add_handler(co.heartbeat_cob_id(node), self._on_heartbeat)
        can_if.add_handler(co.emcy_cob_id(node), self._on_emcy)
        can_if.add_handler(co.sevcon_status_cob_id(node), self._on_status_pdo)
        can_if.add_handler(co.sevcon_speed_cob_id(node), self._on_speed_pdo)

    # ------------------------------------------------------------------ helpers
    def log(self, level, text):
        self._log_fn(level, f"[{self.name} node {self.node}] {text}")

    def set_state(self, state, reason="", only_from=None):
        """Change state (only if the current state is in ``only_from``, when given: then a state set
        meanwhile by the receive thread, e.g. RESET after a reboot, is never overwritten)."""
        with self._lock:
            if state == self.state or (only_from is not None and self.state not in only_from):
                return
            old, self.state = self.state, state
        level = "error" if state in (FAULT, RESET, COMM_LOST, ERROR) else "info"
        self.log(level, f"{old} -> {state}" + (f": {reason}" if reason else ""))

    def fail(self, state, text):
        """Record the error, change state and raise DriveStepError (a RESET set meanwhile is kept)."""
        self.last_error = text
        self.set_state(state, text, only_from=(OFFLINE, STARTING, READY, ENABLING, ENABLED, FAULT, ERROR))
        raise DriveStepError(f"{self.name} (node {self.node}): {text}")

    def cia402(self):
        return "UNKNOWN" if self.statusword is None else co.cia402_state(self.statusword)

    def velocity_rad_s(self):
        """Wheel speed feedback in rad/s, or None."""
        if self.velocity_rpm is None:
            return None
        return rpm_to_wheel_rad_s(self.velocity_rpm, self.gear_ratio, self.direction)

    # ------------------------------------------------------------------ receive handlers
    def _on_heartbeat(self, msg):
        if not msg.data:
            return
        state = msg.data[0] & 0x7F
        self.last_heartbeat = time.monotonic()
        previous, self.nmt_state = self.nmt_state, state
        if state == 0x00 and (self.started or self.state not in (OFFLINE, STARTING)):
            # Boot-up frame: the drive restarted (logic power dip, E-stop ...). Its login,
            # heartbeat setting and NMT state are gone; the driver will start it again.
            self.started = False
            self.brake_released = False
            self.last_error = "the drive restarted (boot-up frame): login lost"
            self.set_state(RESET, self.last_error)
        elif previous is not None and previous != state:
            self.log("info", f"NMT {co.nmt_state_name(previous)} -> {co.nmt_state_name(state)}")
        if state not in (0x00, 0x05) and self.started and self.state in (READY, ENABLING, ENABLED):
            # Left OPERATIONAL (another NMT master on the bus, or the drive's own reaction to a
            # communication error): command PDOs are ignored now, so the drive would keep its last
            # speed. The driver stops everything; reset_faults starts the drive again.
            self.last_error = (f"left NMT operational (now {co.nmt_state_name(state)}): it ignores speed "
                               "commands. Another CANopen master on the bus? reset_faults restarts it")
            self.set_state(FAULT, self.last_error)
        if self.state == COMM_LOST and self.started:
            if self._state_before_loss in (READY, OFFLINE, STARTING):
                self.set_state(READY, "heartbeat is back")
            else:
                self.last_error = (f"heartbeat came back after a loss (it was {self._state_before_loss}): "
                                   "reset faults, then enable")
                self.set_state(FAULT, self.last_error)

    def _on_emcy(self, msg):
        emcy = co.parse_emcy(msg.data)
        if emcy.is_reset:
            self.log("info", "EMCY: error cleared")
            return
        fault_id = emcy.vendor[0] | (emcy.vendor[1] << 8)     # Sevcon fault ID in bytes 3-4
        severity, text = sevcon_fault_text(fault_id)
        self.last_emcy = f"EMCY 0x{emcy.error_code:04X}: Sevcon fault {text}"
        self.log({"info": "info", "warning": "warning"}.get(severity, "error"),
                 self.last_emcy + f" [raw {bytes(msg.data).hex(' ').upper()}]")

    def _on_status_pdo(self, msg):
        if len(msg.data) >= 8 and self.feedback_pdos["status"]:
            self._set_statusword(msg.data[6] | (msg.data[7] << 8))

    def _on_speed_pdo(self, msg):
        if len(msg.data) >= 8 and self.feedback_pdos["speed"]:
            self.velocity_rpm = int.from_bytes(msg.data[4:8], "little", signed=True)
            self.velocity_time = time.monotonic()

    def _set_statusword(self, sw, read_started=None):
        """New status word (from the status PDO, or from an SDO read started at ``read_started``)."""
        if read_started is not None and self.status_time is not None and self.status_time > read_started:
            return                       # a newer status PDO arrived while the SDO read ran: keep it
        old, self.statusword = self.statusword, sw
        self.status_time = time.monotonic()
        if old is not None and co.cia402_state(old) != co.cia402_state(sw):
            self.log("info", f"CiA 402 {co.cia402_state(old)} -> {co.cia402_state(sw)} (0x{sw:04X})")
        if self.state == ENABLED and co.cia402_state(sw) != co.OPERATION_ENABLED:
            # Same check as the old DS402_node::process_state: the drive switched itself off
            # (fault, E-stop cut the motor power ...). The driver then stops all wheels.
            self.last_error = f"dropped out of Operation enabled (status 0x{sw:04X}, {co.cia402_state(sw)})"
            self.set_state(FAULT, self.last_error)

    # ------------------------------------------------------------------ control loop (20 Hz)
    def command_pdo(self, motion_allowed):
        """Command PDO for this cycle, or None. Speed is 0 unless ENABLED and motion is allowed."""
        rpm = 0
        if motion_allowed and self.state == ENABLED:
            limit = self.cfg.max_wheel_speed_rad_s
            rad_s = max(-limit, min(limit, self.target_rad_s))
            rpm = max(-MAX_MOTOR_RPM, min(MAX_MOTOR_RPM,
                                          wheel_rad_s_to_rpm(rad_s, self.gear_ratio, self.direction)))
        self.target_rpm = rpm
        if not self.started or self.state in (RESET, OFFLINE, ERROR) or self.speed_method != "pdo":
            return None
        # Sent every cycle (the old code sent it on change only). Cyclic sending also keeps
        # a drive happy that has an RPDO timeout stored.
        return sevcon_command_payload(self.controlword, rpm, MAX_TORQUE)

    def supervise(self, now):
        """Heartbeat watch, called by the control loop."""
        if not self.started or self.state in (RESET, ERROR, COMM_LOST) or self.last_heartbeat is None:
            return
        age = now - self.last_heartbeat
        if age > HEARTBEAT_TIMEOUT_S:
            self._state_before_loss = self.state
            self.last_error = f"no heartbeat for {age:.1f} s (power lost, bus-off or cable?)"
            self.set_state(COMM_LOST, self.last_error)

    def sdo_step(self, now):
        """Called every 50 ms by the driver's SDO thread (never by the control loop).

        - SDO speed method: write 0x60FF when the speed changes, at least every 0.5 s (V1 way).
        - Status/speed PDOs missing or not verified: read 0x6041/0x606C by SDO instead.
        """
        if not self.started or self.state in (RESET, ERROR, COMM_LOST):
            return
        try:
            if self.speed_method == "sdo":
                sent_rpm, sent_time = self._sdo_speed_sent
                if self.target_rpm != sent_rpm or now - sent_time > SDO_SPEED_REFRESH_S:
                    self.sdo.write(OBJ_TARGET_SPEED, 0, "<i", self.target_rpm)
                    self._sdo_speed_sent = (self.target_rpm, now)
            if not self.feedback_pdos["status"] or self.status_time is None or now - self.status_time > STATUS_STALE_S:
                t = time.monotonic()
                self._set_statusword(self.sdo.read_uint(OBJ_STATUSWORD, 0), read_started=t)
            if not self.feedback_pdos["speed"] or self.velocity_time is None or now - self.velocity_time > STATUS_STALE_S:
                self.velocity_rpm = self.sdo.read_int(OBJ_VELOCITY, 0)
                self.velocity_time = time.monotonic()
        except SdoError as exc:
            self.last_error = str(exc)

    # ------------------------------------------------------------------ START (steps 1-6)
    def login(self):
        """Step 1. The password value is never logged."""
        try:
            level = self.sdo.read_uint(OBJ_ACCESS, 1)
            if level < REQUIRED_ACCESS_LEVEL:
                self.sdo.write(OBJ_ACCESS, 2, "<H", int(self.cfg.sevcon_password) & 0xFFFF)
                level = self.sdo.read_uint(OBJ_ACCESS, 1)
        except SdoTimeoutError as exc:
            self.fail(ERROR, f"no answer (drive off, wrong node ID or bus problem): {exc}")
        except SdoError as exc:
            self.fail(ERROR, f"login refused: {exc}")
        self.access_level = level
        if level < REQUIRED_ACCESS_LEVEL:
            self.fail(ERROR, f"login only reached access level {level}, need {REQUIRED_ACCESS_LEVEL}: "
                             "check sevcon_password in the config (SEVCON_LOGIN.md)")

    def start(self):
        """Steps 1-6. Raises DriveStepError on failure."""
        self.prepare()
        self.finish_start()

    def prepare(self):
        """Steps 1-2: log in, make safe. At start-up the driver runs this on all drives at once."""
        self.started = False
        self.brake_released = False
        self.controlword = co.CW_DISABLE_VOLTAGE
        self.target_rad_s = 0.0
        self.set_state(STARTING)
        self.login()
        self.make_safe()

    def finish_start(self):
        """Steps 3-6 (after prepare)."""
        try:
            if self.sdo.read_uint(OBJ_HEARTBEAT, 0) != HEARTBEAT_PRODUCER_MS:
                self.sdo.write(OBJ_HEARTBEAT, 0, "<H", HEARTBEAT_PRODUCER_MS)
        except SdoError as exc:
            self.fail(ERROR, f"heartbeat setting 0x1017 failed: {exc}")
        self.watchdog_ok = None
        watchdog_ms = int(self.cfg.sevcon_watchdog_ms)
        if watchdog_ms > 0:
            self.set_watchdog(watchdog_ms)
        self.can_if.send(*co.nmt_start_frame(self.node))
        deadline = time.monotonic() + 3.0
        while self.nmt_state != 0x05 and time.monotonic() < deadline:
            time.sleep(0.02)
        if self.nmt_state != 0x05:
            self.log("warning", "no 'operational' heartbeat after NMT Start")
        try:
            mode = self.sdo.read_int(OBJ_MODE_DISPLAY, 0)
        except SdoError as exc:
            self.fail(ERROR, f"mode read 0x6061 failed: {exc}")
        if mode != PROFILE_VELOCITY_MODE:
            self.fail(ERROR, f"mode 0x6061 = {mode}, expected 3 (profile velocity). The mode is stored "
                             "in the drive; set it with Sevcon DVT (README 7). This driver never writes it.")
        self.check_command_pdo()
        self.check_feedback_pdos()
        self.read_diagnostics()
        try:
            stored = self.sdo.read_uint(OBJ_MAX_ACCEL, 0)    # logged: what the drive had (the first driver, V1, used it)
        except SdoError:
            stored = None
        try:
            self.sdo.write(OBJ_MAX_ACCEL, 0, "<I", MAX_ACCELERATION)
            if stored != MAX_ACCELERATION:
                self.log("info", f"0x6083 max acceleration was {stored}, set to {MAX_ACCELERATION} (old system value)")
        except SdoError as exc:
            self.log("warning", f"0x6083 write failed (continuing): {exc}")
        try:
            self._set_statusword(self.sdo.read_uint(OBJ_STATUSWORD, 0))
        except SdoError as exc:
            self.log("warning", f"status word read failed: {exc}")
        if self.last_heartbeat is None:
            self.last_heartbeat = time.monotonic()   # no heartbeat at all from now on -> COMM_LOST in 2 s
        self.started = True
        self.last_error = ""
        if self.cia402() in (co.FAULT, co.FAULT_REACTION):
            # one fault reset (0x0080) at start. New: the old code reset faults only inside the enable
            # (command.cpp:41) and only warned at start (DS402_driver.cpp:184-187)
            self.read_fault_list()
            if not self.fault_reset():
                self.last_error = "the drive reports a fault that does not clear (see the fault list above)"
                self.set_state(FAULT, self.last_error)
                return
            self.log("info", "an old fault was cleared (control word 0x0080)")
        if self.brake_released:
            self.apply_brake()                       # not written yet (drive was in fault) or refused before
        self.set_state(READY, f"logged in, {self.cia402()}, speed by {self.speed_method.upper()}")

    def make_safe(self):
        """Step 2: brake on, and switch the drive off if a previous run left it on. Never trusts
        what this program believes: the last run may have been killed while driving."""
        try:
            self._set_statusword(self.sdo.read_uint(OBJ_STATUSWORD, 0))
        except SdoError as exc:
            self.log("warning", f"status word read failed: {exc}")
        if self.cia402() in (co.OPERATION_ENABLED, co.SWITCHED_ON, co.READY_TO_SWITCH_ON):
            self.log("warning", f"found switched on ({self.cia402()}): the last run did not switch it off. "
                                "Speed 0, waiting for the wheel to stop, then off")
            try:
                self.sdo.write(OBJ_TARGET_SPEED, 0, "<i", 0)
                deadline = time.monotonic() + SAFE_START_STOP_WAIT_S
                while time.monotonic() < deadline and abs(self.sdo.read_int(OBJ_VELOCITY, 0)) > STOPPED_RPM:
                    time.sleep(0.1)
            except SdoError as exc:
                self.log("error", f"speed 0 at start failed: {exc}")
        # brake first, then power stage off (same order as every switch-off)
        self.brake_released = True        # unknown until the write below succeeds
        if self.cia402() in (co.FAULT, co.FAULT_REACTION):
            return                        # outputs are off in fault (write refused); written after the fault reset
        self.apply_brake()
        if self.cia402() in (co.OPERATION_ENABLED, co.SWITCHED_ON, co.READY_TO_SWITCH_ON):
            try:
                self.sdo.write(OBJ_CONTROLWORD, 0, "<H", co.CW_DISABLE)
                self._wait_cia402((co.SWITCH_ON_DISABLED, co.NOT_READY), DISABLE_TIMEOUT_S)
            except SdoError as exc:
                self.log("error", f"switching off at start (0x000D) failed: {exc}")

    def set_watchdog(self, watchdog_ms):
        """Optional (sevcon_watchdog_ms > 0; off in the old system and V1): the drive watches the PC
        heartbeat 0x745 and faults (stops) by itself if this driver dies or hangs. The value is read
        back; a drive that does not take it is NOT started (you asked for this protection)."""
        wanted = (LINAK_MASTER_NODE_ID << 16) | (watchdog_ms & 0xFFFF)
        try:
            if self.sdo.read_uint(0x1016, 1) != wanted:
                self.sdo.write(0x1016, 1, "<I", wanted)
            value = self.sdo.read_uint(0x1016, 1)
        except SdoError as exc:
            value, err = None, str(exc)
        else:
            err = f"read back 0x{value:08X}, wanted 0x{wanted:08X}"
        self.watchdog_ok = value == wanted
        if not self.watchdog_ok:
            self.fail(ERROR, f"watchdog 0x1016/1 could not be set ({err}). Switch the drive's logic power "
                             "off and on (it then accepts it), or set sevcon_watchdog_ms: 0 to run without it")
        self.log("info", f"watchdog on: the drive stops if the PC heartbeat 0x745 is missing {watchdog_ms} ms")

    def zero_speed(self):
        """0x60FF = 0 by SDO (works even when the drive ignores PDOs). Never raises."""
        self.target_rad_s = 0.0
        try:
            self.sdo.write(OBJ_TARGET_SPEED, 0, "<i", 0)
            self._sdo_speed_sent = (0, time.monotonic())
        except SdoError as exc:
            self.log("error", f"speed 0 by SDO failed: {exc}")

    def check_command_pdo(self):
        """Step 5 (read only): is the drive's stored command PDO what this driver sends?

        The old code ASSUMED the layout control word (16 bit) / target speed (32 bit) /
        max torque (16 bit) on COB-ID 0x200 + node (README 6.3). Here it is read from the
        drive (0x1400-0x1404 sub 1 and 0x1600-0x1604). If it matches, speeds go by PDO;
        if not (or unreadable), the speed is written to 0x60FF by SDO like V1 did, and no
        command PDO is sent, so a different layout can never receive wrong values.
        ``speed_method`` in the config can force 'pdo' or 'sdo'."""
        if self.cfg.speed_method in ("pdo", "sdo"):
            self.speed_method = self.cfg.speed_method
            return
        expected = [(0x6040, 0, 16), (0x60FF, 0, 32), (0x6072, 0, 16)]
        try:
            for k in range(5):
                cob = self.sdo.read_uint(0x1400 + k, 1)
                if cob & 0x80000000 or (cob & 0x7FF) != co.command_cob_id(self.node):
                    continue
                count = self.sdo.read_uint(0x1600 + k, 0)
                entries = [self.sdo.read_uint(0x1600 + k, i) for i in range(1, count + 1)]
                mapping = [(e >> 16, (e >> 8) & 0xFF, e & 0xFF) for e in entries]
                if mapping == expected:
                    self.speed_method = "pdo"
                    self.log("info", "stored command PDO verified: speed by PDO")
                else:
                    self.speed_method = "sdo"
                    self.log("warning", f"stored command PDO is {mapping}, not the expected layout: speed by SDO")
                return
            self.speed_method = "sdo"
            self.log("warning", "no stored command PDO on 0x%03X: speed by SDO" % co.command_cob_id(self.node))
        except SdoError as exc:
            self.speed_method = "sdo"
            self.log("warning", f"could not read the stored PDO layout ({exc}): speed by SDO")

    def check_feedback_pdos(self):
        """Read only: are the stored status / speed PDOs what this driver decodes (status word 0x6041 in
        bytes 6-7 of 0x280 + node, speed 0x606C in bytes 4-7 of 0x480 + node; old sevcon_node.cpp:75,87)?
        A PDO that is missing, different or unreadable is ignored; the value is then read by SDO."""
        wanted = {"status": (co.sevcon_status_cob_id(self.node), 0x6041, 48, 16),
                  "speed": (co.sevcon_speed_cob_id(self.node), 0x606C, 32, 32)}
        found = {name: False for name in wanted}
        try:
            for k in range(5):
                cob = self.sdo.read_uint(0x1800 + k, 1)
                name = next((n for n, w in wanted.items() if w[0] == cob & 0x7FF), None)
                if name is None or cob & 0x80000000:
                    continue
                bit = 0
                for i in range(1, self.sdo.read_uint(0x1A00 + k, 0) + 1):
                    entry = self.sdo.read_uint(0x1A00 + k, i)
                    if (entry >> 16, bit, entry & 0xFF) == wanted[name][1:]:
                        found[name] = True
                    bit += entry & 0xFF
        except SdoError as exc:
            self.log("warning", f"could not read the stored status/speed PDO layout ({exc})")
        self.feedback_pdos = found
        for name, ok in found.items():
            if not ok:
                cob, index, bit, _size = wanted[name]
                self.log("warning", f"{name} PDO 0x{cob:03X} with 0x{index:04X} at byte {bit // 8} not found in the "
                                    f"drive: {name} read by SDO instead (slower)")

    def read_diagnostics(self):
        """Read-only survey of settings that can disturb the bus; logged, never written."""
        for index, sub, meaning, is_bad in DIAGNOSTIC_OBJECTS:
            try:
                value = self.sdo.read_uint(index, sub)
            except SdoError:
                continue
            if is_bad(value):
                self.log("warning", f"0x{index:04X}/{sub} = 0x{value:X}: {meaning}")
        self.check_heartbeat_consumer()

    def check_heartbeat_consumer(self):
        """Read only: decode the drive's heartbeat consumer list 0x1016 (sub n = watched node << 16 | ms).
        A drive watching a heartbeat that stops (or comes too slowly) faults with 0x530B "CANopen
        Heartbeat Failed". V1 sent the PC heartbeat as node 1 (0x701); this driver sends node 69 (0x745)."""
        try:
            count = min(self.sdo.read_uint(0x1016, 0), 7)
        except SdoError:
            count = 1
        for sub in range(1, count + 1):
            try:
                value = self.sdo.read_uint(0x1016, sub)
            except SdoError:
                continue
            node, ms = (value >> 16) & 0x7F, value & 0xFFFF
            if node == 0 or ms == 0:
                continue                                   # entry not used
            text = f"heartbeat check 0x1016/{sub} = 0x{value:08X}: watches node {node} (0x{0x700 + node:03X}), {ms} ms"
            if node == LINAK_MASTER_NODE_ID:
                self.log("info", f"{text}: the PC heartbeat 0x745 this driver sends every 50 ms: OK")
            elif node in SEVCON_NODE_IDS and node != self.node and ms > 2 * HEARTBEAT_PRODUCER_MS:
                self.log("warning", f"{text}: Sevcon node {node}'s own heartbeat (every {HEARTBEAT_PRODUCER_MS} "
                                    f"ms). This drive faults (0x530B) if node {node} is switched off")
            else:
                self.log("error", f"{text}: this heartbeat is missing or too slow with this driver (V1 sent "
                                  "0x701 every 50 ms as node 1; this driver sends 0x745 = node 69), so the drive "
                                  "can fault with 0x530B CANopen Heartbeat Failed. Fix: set sevcon_watchdog_ms "
                                  f"(e.g. {max(ms, 500)}) in config/wheel_system.yaml: the driver then writes "
                                  "node 69 into 0x1016/1 at start. Or clear the entry with Sevcon DVT")

    # ------------------------------------------------------------------ ENABLE (steps 7-9)
    def precharge(self):
        """Step 7: skip if the capacitor is already charged, else precharge (max 5 s)."""
        try:
            minimum = self.sdo.read_uint(OBJ_MIN_PRECHARGE, 0)
            voltage = self.sdo.read_uint(OBJ_CAP_VOLTAGE, 0)
            self.capacitor_v = voltage / 16.0
            if voltage >= minimum:
                return
            self.log("info", f"capacitor {voltage / 16:.1f} V < {minimum / 16:.1f} V: precharging")
            self.sdo.write(OBJ_PRECHARGE, 0, "<B", 1)
            deadline = time.monotonic() + PRECHARGE_TIMEOUT_S
            while voltage < minimum:
                if self.cancel_requested():
                    raise Cancelled(f"{self.name}: stopped during precharge")
                if time.monotonic() > deadline:
                    self.read_fault_list()
                    self.fail(FAULT, f"precharge failed: capacitor {voltage / 16:.1f} V after "
                                     f"{PRECHARGE_TIMEOUT_S:.0f} s (need {minimum / 16:.1f} V)")
                time.sleep(0.05)
                voltage = self.sdo.read_uint(OBJ_CAP_VOLTAGE, 0)
                self.capacitor_v = voltage / 16.0
        except SdoError as exc:
            self.fail(FAULT, f"precharge step failed: {exc}")

    def release_brake(self):
        """Step 8: 24 V on output 2. Login checked first; written every time (V1 bug fix)."""
        try:
            if self.sdo.read_uint(OBJ_ACCESS, 1) < REQUIRED_ACCESS_LEVEL:
                self.log("warning", "access level dropped: logging in again")
                self.login()
            if self.cancel_requested():          # STOP / shutdown while the reads above waited
                raise Cancelled(f"{self.name}: stopped before the brake release")
            self.sdo.write(OBJ_ANALOG_OUT, 2, "<h", BRAKE_RELEASE_VALUE)
        except SdoError as exc:
            self.fail(FAULT, f"brake release (0x6C11/2 = 0x1800) refused: {exc}")
        self.brake_released = True
        self.log("info", "brake released (24 V on output 2)")

    def apply_brake(self):
        """0 V on output 2: the spring brake engages. Never raises; True if the drive confirmed it."""
        try:
            self.sdo.write(OBJ_ANALOG_OUT, 2, "<h", 0)
        except SdoError as exc:
            self.log("error", f"could not switch the brake output off: {exc}")
            return False
        self.brake_released = False
        self.log("info", "brake applied (output 2 = 0 V)")
        return True

    def _send_controlword(self, cw):
        """Control word by SDO (always answered or refused), plus in the PDO when PDOs are used."""
        self.controlword = cw
        if self.speed_method == "pdo":
            self.can_if.send(co.command_cob_id(self.node), sevcon_command_payload(cw, 0, MAX_TORQUE))
        self.sdo.write(OBJ_CONTROLWORD, 0, "<H", cw)

    def _wait_cia402(self, wanted, timeout, stop_on_fault=True, cancellable=False):
        """Wait until the CiA 402 state is in ``wanted`` (or FAULT); return the state or None."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if cancellable and self.cancel_requested():
                raise Cancelled(f"{self.name}: stopped while waiting for {'/'.join(wanted)}")
            try:
                if self.status_time is None or time.monotonic() - self.status_time > STATUS_STALE_S:
                    t = time.monotonic()
                    self._set_statusword(self.sdo.read_uint(OBJ_STATUSWORD, 0), read_started=t)
            except SdoError as exc:
                self.last_error = str(exc)
            state = self.cia402()
            if state in wanted or (stop_on_fault and state == co.FAULT):
                return state
            time.sleep(0.02)
        return None

    def fault_reset(self):
        """Control word 0x0080; True if the fault cleared."""
        try:
            self._send_controlword(co.CW_FAULT_RESET)
            state = self._wait_cia402((co.SWITCH_ON_DISABLED, co.READY_TO_SWITCH_ON), DISABLE_TIMEOUT_S,
                                       stop_on_fault=False)
            self._send_controlword(co.CW_DISABLE_VOLTAGE)
        except SdoError as exc:
            self.log("error", f"fault reset failed: {exc}")
            return False
        if state in (co.SWITCH_ON_DISABLED, co.READY_TO_SWITCH_ON):
            self.active_faults = []
            return True
        self.read_fault_list()
        return False

    def switch_on(self):
        """Step 9: 0x0006 -> 0x0007 -> 0x000F (fault reset first if the drive is in fault)."""
        self.set_state(ENABLING)
        self.target_rad_s = 0.0
        try:
            # V1: speed 0 before switching on. Done for PDO drives too: 0x60FF keeps the last value
            # a drive received, and it must never start with an old speed.
            self.sdo.write(OBJ_TARGET_SPEED, 0, "<i", 0)
            self._sdo_speed_sent = (0, time.monotonic())
            self._set_statusword(self.sdo.read_uint(OBJ_STATUSWORD, 0))
            if self.cia402() in (co.FAULT, co.FAULT_REACTION):
                self.read_fault_list()
                self.fault_reset()
            for cw, wanted in ((co.CW_SHUTDOWN, co.READY_TO_SWITCH_ON),
                               (co.CW_SWITCH_ON, co.SWITCHED_ON),
                               (co.CW_ENABLE_OPERATION, co.OPERATION_ENABLED)):
                self._send_controlword(cw)
                if self._wait_cia402((wanted,), STEP_TIMEOUT_S, cancellable=True) != wanted:
                    sw = self.statusword or 0
                    raise DriveStepError(f"control word 0x{cw:04X} did not reach {wanted} within "
                                         f"{STEP_TIMEOUT_S:.0f} s (status 0x{sw:04X}, {co.cia402_state(sw)})")
        except Cancelled:
            try:
                self._send_controlword(co.CW_DISABLE_VOLTAGE)
            except SdoError:
                pass
            self.set_state(READY, "switch-on stopped", only_from=(ENABLING,))
            raise
        except (SdoError, DriveStepError) as exc:
            self.read_fault_list()
            try:
                self._send_controlword(co.CW_DISABLE_VOLTAGE)
            except SdoError:
                pass
            faults = ", ".join(self.active_faults) or "none reported"
            self.fail(FAULT, f"switch-on failed: {exc}. Active faults: {faults}. Most common cause: "
                             "no main power to the drive (main contactor off)")
        with self._lock:
            # A boot-up frame during the switch-on (power dip) set RESET: then the drive is NOT on.
            if not self.started or self.state != ENABLING:
                rebooted = True
            else:
                rebooted = False
                self.state = ENABLED
        if rebooted:
            raise DriveStepError(f"{self.name} (node {self.node}): the drive restarted or faulted during "
                                 f"switch-on ({self.state}: {self.last_error})")
        self.log("info", "ENABLING -> ENABLED: Operation enabled")

    # ------------------------------------------------------------------ DISABLE
    def disable(self):
        """Speed 0 and control word 0x000D (old disable). Never raises; True if the drive accepted it."""
        self.target_rad_s = 0.0
        if not self.started:
            return True
        # change state BEFORE 0x000D, so leaving Operation enabled is not taken for a fault
        self.set_state(READY, "disabling (0x000D)", only_from=(ENABLED, ENABLING))
        try:
            self._send_controlword(co.CW_DISABLE)
            state = self._wait_cia402((co.SWITCH_ON_DISABLED, co.READY_TO_SWITCH_ON, co.NOT_READY), DISABLE_TIMEOUT_S)
        except SdoError as exc:
            self.log("error", f"disable (0x000D) failed: {exc}")
            return False
        if state is None:                    # accepted, but the status word never showed "off"
            self.log("error", f"disable (0x000D) accepted but the drive still reports {self.cia402()}")
            return False
        return True

    def read_fault_list(self):
        """Active faults from 0x5300 (old sevcon_node.cpp:97-147), names from the fault table."""
        try:
            count = self.sdo.read_uint(OBJ_FAULT_LIST, 1)
            faults = []
            for i in range(min(count, 16)):
                self.sdo.write(OBJ_FAULT_LIST, 2, "<H", i)
                faults.append(sevcon_fault_text(self.sdo.read_uint(OBJ_FAULT_LIST, 3))[1])
        except SdoError as exc:
            self.log("error", f"could not read the fault list (0x5300): {exc}")
            return
        self.active_faults = faults
        if faults:
            self.log("error", f"{len(faults)} active fault(s): " + "; ".join(faults))

    # ------------------------------------------------------------------ status
    def status(self, now):
        age = None if self.last_heartbeat is None else round(now - self.last_heartbeat, 2)
        vel = self.velocity_rad_s()
        return {
            "device": self.name, "node": self.node, "state": self.state,
            "cia402": self.cia402(), "access_level": self.access_level, "heartbeat_age_s": age,
            "brake_released": self.brake_released, "capacitor_v": self.capacitor_v,
            "speed_method": self.speed_method, "target_rpm": self.target_rpm, "watchdog_ok": self.watchdog_ok,
            "speed_rad_s": None if vel is None else round(vel, 4),
            "last_error": self.last_error, "last_emcy": self.last_emcy,
            "active_faults": list(self.active_faults),
            "sdo_aborts": self.sdo.abort_count, "sdo_timeouts": self.sdo.timeout_count,
        }
