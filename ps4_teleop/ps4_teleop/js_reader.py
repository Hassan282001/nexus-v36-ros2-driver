"""Fallback controller input: read /dev/input/js0 directly (standard library only).

Only used when the ROS 2 ``joy`` package is not installed (``input_source:=device``). The Linux joystick API (linux/joystick.h) delivers
8-byte events: u32 time (ms), s16 value, u8 type (1 = button, 2 = axis,
0x80 = initial state), u8 number.

To look exactly like joy_node's sensor_msgs/Joy, axis values are converted to
-value / 32767 (stick left/up = +1, triggers +1 released / -1 pressed, d-pad
left/up = +1). Button and axis numbers are the kernel's (hid-playstation for a
DualShock 4: buttons 0 Cross, 1 Circle, 2 Triangle, 3 Square, 4 L1, 5 R1, 6 L2,
7 R2, 8 Share, 9 Options, 10 PS, 11 L3, 12 R3; axes 0 LX, 1 LY, 2 L2, 3 RX,
4 RY, 5 R2, 6 d-pad X, 7 d-pad Y). Confirm on our controller with
``jstest /dev/input/js0``.
"""

import errno
import os
import select
import struct
import threading
import time

JS_EVENT_FORMAT = "IhBB"
JS_EVENT_SIZE = struct.calcsize(JS_EVENT_FORMAT)   # 8
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80


def decode_event(data):
    """(time_ms, value, type, number) of one 8-byte joystick event."""
    return struct.unpack(JS_EVENT_FORMAT, data)


def axis_to_joy(value):
    """Raw axis (-32767..32767) -> joy_node convention (negated, -1..1)."""
    return max(-1.0, min(1.0, -value / 32767.0))


class JsState:
    """Axes and buttons built from joystick events."""

    def __init__(self):
        self.axes = []
        self.buttons = []
        self.pressed = set()      # buttons pressed since the last snapshot (a quick tap is not lost)

    def apply(self, value, ev_type, number):
        """Apply one decoded event."""
        kind = ev_type & ~JS_EVENT_INIT
        if kind == JS_EVENT_BUTTON:
            while len(self.buttons) <= number:
                self.buttons.append(0)
            self.buttons[number] = 1 if value else 0
            if value and not ev_type & JS_EVENT_INIT:
                self.pressed.add(number)
        elif kind == JS_EVENT_AXIS:
            while len(self.axes) <= number:
                self.axes.append(0.0)
            self.axes[number] = axis_to_joy(value)


class JsReader:
    """Background thread reading a joystick device; reconnects when it comes back."""

    def __init__(self, path="/dev/input/js0", log=None):
        self.path = path
        self._log = log or (lambda level, text: None)
        self.state = JsState()
        self.connected = False
        self._lock = threading.Lock()
        self._run = False
        self._thread = None

    def start(self):
        """Start the reader thread."""
        self._run = True
        self._thread = threading.Thread(target=self._loop, name="js_reader", daemon=True)
        self._thread.start()

    def stop(self):
        """Stop the reader thread."""
        self._run = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def snapshot(self):
        """(connected, axes, buttons) under the lock; a button pressed since the last call counts as
        pressed even if already released. Not connected if the reader thread died
        (then the last axes are frozen and must not count as live input)."""
        alive = self._thread is not None and self._thread.is_alive()
        with self._lock:
            buttons = [int(b or i in self.state.pressed) for i, b in enumerate(self.state.buttons)]
            self.state.pressed.clear()
            return self.connected and alive, list(self.state.axes), buttons

    def _loop(self):
        fd = None
        last_warn = 0.0
        while self._run:
            if fd is None:
                try:
                    fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
                    with self._lock:
                        self.state = JsState()
                        self.connected = False      # connected once the initial events are read
                    self._log("info", f"controller opened: {self.path}")
                except OSError as exc:
                    now = time.monotonic()
                    if now - last_warn > 5.0:
                        hint = " (add your user to the 'input' group)" if exc.errno == errno.EACCES else ""
                        self._log("warning", f"cannot open {self.path}: {exc.strerror}{hint}; retrying")
                        last_warn = now
                    time.sleep(0.5)
                    continue
            try:
                ready, _, _ = select.select([fd], [], [], 0.05)
                if ready:
                    data = os.read(fd, JS_EVENT_SIZE * 64)
                    if not data:
                        raise OSError(errno.ENODEV, "device closed")
                    with self._lock:
                        for i in range(0, len(data) - JS_EVENT_SIZE + 1, JS_EVENT_SIZE):
                            _t, value, ev_type, number = decode_event(data[i:i + JS_EVENT_SIZE])
                            self.state.apply(value, ev_type, number)
                        # Linux sends one "initial" event per axis and button right after opening,
                        # all in the first read: only now is the state complete.
                        self.connected = True
            except Exception as exc:  # noqa: BLE001 - OSError (unplugged) or anything else: reopen
                if isinstance(exc, OSError) and exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                text = exc.strerror if isinstance(exc, OSError) and exc.strerror else repr(exc)
                self._log("error", f"controller {self.path} lost: {text}")
                with self._lock:
                    self.connected = False
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = None
        if fd is not None:
            os.close(fd)
