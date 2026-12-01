"""CAN bus access with python-can (the only CAN library, as in V1). Pure Python, no ROS.

- ONE receive thread reads every frame and calls the handlers registered for its
  CAN ID. Nothing in the ROS executor ever waits for a CAN frame.
- Sending is serialised with a lock and never raises: a failed send is counted
  and logged at most once per 5 s, with what the error means (interface down or removed ...).
- The periodic SYNC frame (0x080) uses python-can's ``send_periodic``. On SocketCAN
  this is the kernel's broadcast manager, so its timing does not depend on Python.
  (The PC heartbeat 0x745 is sent by the driver's control loop instead, so that it
  also stops when the driver hangs.)
- SocketCAN error frames (bus-off, error passive, no ACK ...) are decoded and
  counted, so bus problems show up in the log and in /wheel_driver/status.
"""

import errno
import os
import threading
import time

import can

from .canopen import describe_error_frame


def check_socketcan_up(channel):
    """Raise OSError with the fix when a SocketCAN interface is missing or down (python-can
    itself only says 'No such device', or opens a down interface and then every send fails)."""
    up_cmd = f"sudo ip link set {channel} up type can bitrate 500000"
    if not os.path.isdir(f"/sys/class/net/{channel}"):
        raise OSError(f"CAN interface {channel} does not exist. Plug in the PEAK USB adapter "
                      f"(check: ip -details link show {channel}), then: {up_cmd}")
    with open(f"/sys/class/net/{channel}/flags") as f:
        if not int(f.read(), 16) & 0x1:                       # IFF_UP
            raise OSError(f"CAN interface {channel} is down. Bring it up: {up_cmd} "
                          f"(a virtual test interface: sudo ip link set {channel} up)")


class CanInterface:
    """Owns the python-can bus, the receive thread and the periodic frames."""

    def __init__(self, interface, channel, log, bus=None):
        """interface/channel: as ``can.Bus`` (V1: socketcan / can0). ``bus``: an
        already opened bus (offline tests). For SocketCAN the bitrate (500 kbit/s)
        is set with ``ip link``, not here."""
        self._log = log
        self.channel = channel
        if bus is None and interface == "socketcan":
            check_socketcan_up(channel)
        self.bus = bus or can.Bus(interface=interface, channel=channel)
        self._handlers = {}
        self._send_lock = threading.Lock()
        self._periodic = {}
        self._running = False
        self._thread = None
        self._last_send_error_log = 0.0
        self._last_error_frame_log = 0.0
        self.rx_frames = 0
        self.tx_frames = 0
        self.tx_errors = 0
        self.error_frames = {}
        self.bus_state = "UNKNOWN"
        self.last_bus_error = ""

    def add_handler(self, can_id, callback):
        """Call ``callback(msg)`` from the receive thread for every frame with this ID.
        Register all handlers before ``start()``."""
        self._handlers.setdefault(can_id, []).append(callback)

    def start(self):
        """Start the receive thread."""
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, name="can_rx", daemon=True)
        self._thread.start()
        self._log("info", f"CAN: listening on {self.channel}")

    def close(self):
        """Stop the periodic frames and the receive thread, then close the bus."""
        for name in list(self._periodic):
            self.stop_periodic(name)
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            self.bus.shutdown()
        except Exception as exc:  # noqa: BLE001 - shutting down: report and continue
            self._log("warning", f"CAN: error while closing the bus: {exc}")

    def send(self, can_id, data):
        """Send one standard data frame. Returns True if it was handed to the bus."""
        msg = can.Message(arbitration_id=can_id, data=bytes(data), is_extended_id=False)
        try:
            with self._send_lock:
                self.bus.send(msg, timeout=0.05)
            self.tx_frames += 1
            return True
        except Exception as exc:  # noqa: BLE001 - CanError/OSError, or ValueError on a closed bus: never raise
            self.tx_errors += 1
            hint = self._error_hint(exc)
            now = time.monotonic()
            if now - self._last_send_error_log > 5.0:
                self._last_send_error_log = now
                self._log("error", f"CAN send of 0x{can_id:03X} failed: {exc}. {hint}")
            return False

    def _error_hint(self, exc):
        """What a send/receive error means and what to do; also sets bus_state."""
        code = getattr(exc, "error_code", None) or getattr(exc, "errno", None)
        up_cmd = f"sudo ip link set {self.channel} up type can bitrate 500000"
        if code == errno.ENETDOWN:
            self.bus_state = "DOWN"
            return (f"{self.channel} is down: nothing reaches the robot. Bring it up ({up_cmd}), "
                    "then reset_faults and enable")
        if code in (errno.ENXIO, errno.ENODEV):
            self.bus_state = "REMOVED"
            return (f"{self.channel} was removed (USB adapter unplugged?): nothing reaches the robot. This driver "
                    f"cannot use it again: plug the adapter in, {up_cmd}, then restart the driver")
        if code == errno.ENOBUFS:
            return "transmit buffer full: no other device acknowledges the frames (devices off, wrong bitrate?)"
        return "bus-off, wrong bitrate, or no other device powered?"

    def start_periodic(self, name, can_id, data, period_s):
        """Send a frame every ``period_s`` seconds until ``stop_periodic(name)``."""
        self.stop_periodic(name)
        msg = can.Message(arbitration_id=can_id, data=bytes(data), is_extended_id=False)
        try:
            self._periodic[name] = self.bus.send_periodic(msg, period_s)
        except (can.CanError, OSError, NotImplementedError) as exc:
            self._log("error", f"CAN: could not start {name} (0x{can_id:03X}): {exc}")
            return False
        self._log("info", f"CAN: {name} 0x{can_id:03X} every {period_s * 1000:.0f} ms")
        return True

    def stop_periodic(self, name):
        task = self._periodic.pop(name, None)
        if task is not None:
            try:
                task.stop()
            except Exception as exc:  # noqa: BLE001
                self._log("warning", f"CAN: stopping {name} failed: {exc}")

    def periodic_running(self, name):
        return name in self._periodic

    def _rx_loop(self):
        last_report = 0.0
        while self._running:
            try:
                msg = self.bus.recv(timeout=0.1)
            except Exception as exc:  # noqa: BLE001 - this thread must survive any receive error
                if self._running:
                    hint = self._error_hint(exc)
                    if time.monotonic() - last_report > 5.0:     # e.g. USB adapter unplugged: once per 5 s
                        last_report = time.monotonic()
                        self._log("error", f"CAN receive error: {exc}. {hint}. The devices' heartbeats are "
                                           "lost, so the driver stops everything")
                    time.sleep(0.1)
                continue
            if msg is None:
                continue
            if msg.is_error_frame:
                self._on_error_frame(msg)
                continue
            if msg.is_remote_frame or msg.is_extended_id:
                continue
            self.rx_frames += 1
            if self.bus_state in ("UNKNOWN", "NO_ACK", "DOWN"):     # frames arrive again
                self.bus_state = "OK"
            for callback in self._handlers.get(msg.arbitration_id, ()):
                try:
                    callback(msg)
                except Exception as exc:  # noqa: BLE001 - one bad handler must not stop the bus
                    self._log("error", f"CAN handler for 0x{msg.arbitration_id:03X} failed: {exc!r}")

    def _on_error_frame(self, msg):
        key, text = describe_error_frame(msg.arbitration_id, msg.data)
        self.error_frames[key] = self.error_frames.get(key, 0) + 1
        self.last_bus_error = text
        if key in ("BUS_OFF", "ERROR_PASSIVE", "WARNING", "NO_ACK"):
            self.bus_state = key
        elif key == "RESTARTED":
            self.bus_state = "OK"
        now = time.monotonic()
        if now - self._last_error_frame_log > 1.0:
            self._last_error_frame_log = now
            self._log("error", f"CAN error frame on {self.channel}: {text} (counts {self.error_frames})")

    def stats(self):
        """Counters for the status topic."""
        return {"channel": self.channel, "state": self.bus_state, "rx": self.rx_frames,
                "tx": self.tx_frames, "tx_errors": self.tx_errors,
                "error_frames": dict(self.error_frames), "last_error": self.last_bus_error}
