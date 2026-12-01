"""PS4 teleop logic with simulated controller input (sensor_msgs/Joy conventions)."""

import pytest

from ps4_teleop.teleop_logic import TeleopConfig, TeleopLogic

C = TeleopConfig()
RELEASED, FULL = 1.0, -1.0          # trigger axis values


class Pad:
    """A simulated DualShock 4."""

    def __init__(self):
        self.axes = [0.0] * 8
        self.axes[C.axis_brake] = self.axes[C.axis_throttle] = RELEASED
        self.buttons = [0] * 13
        self.logic = TeleopLogic()
        self.t = 10.0

    def step(self, **change):
        for name, value in change.items():
            if name in ("steer", "brake", "throttle", "dpad_vertical"):
                self.axes[getattr(C, "axis_" + name)] = value
            else:
                self.buttons[getattr(C, "button_" + name)] = value
        self.t += 0.05
        self.logic.update_input(self.axes, self.buttons, self.t)
        return self.logic.step(self.t)

    def press(self, name):
        out = self.step(**{name: 1})
        self.step(**{name: 0})
        return out


def test_r2_drives_and_release_stops():
    p = Pad()
    p.step()                                               # triggers seen released: armed
    out = p.step(throttle=0.0)                             # half pressed
    assert out.twist == pytest.approx((0.5 * C.speed_start, 0.0))
    out = p.step(throttle=RELEASED)
    assert out.twist == (0.0, 0.0)                         # zero a few times ...
    p.step(), p.step()
    assert p.step().twist is None                          # ... then silence


def test_untouched_trigger_does_not_drive():
    p = Pad()
    p.axes[C.axis_throttle] = 0.0                          # joy: untouched trigger reads 0.0
    assert p.step().twist is None
    assert p.step(throttle=0.0).twist is None              # still not armed
    p.step(throttle=RELEASED)
    assert p.step(throttle=FULL).twist[0] == pytest.approx(C.speed_start)


def test_l2_brakes_and_reverses():
    p = Pad()
    p.step()
    p.step(throttle=FULL)
    assert p.step(throttle=FULL, brake=FULL).twist == (0.0, 0.0)          # brake wins
    out = p.step(throttle=RELEASED, brake=FULL)                           # R2 let go first ...
    assert out.twist in (None, (0.0, 0.0))                                # ... no reversing
    p.step(throttle=RELEASED, brake=RELEASED)
    assert p.step(brake=FULL).twist[0] == pytest.approx(-0.5 * C.speed_start)   # L2 again: reverse


def test_stick_steers_like_a_car():
    p = Pad()
    p.step()
    vx, w = p.step(throttle=FULL, steer=1.0).twist
    assert w == pytest.approx(vx * C.max_curvature)        # left stick left -> turn left
    assert p.step(throttle=RELEASED, steer=1.0).twist == (0.0, 0.0)   # no turning while stopped


def test_speed_limit_with_r1_l1():
    p = Pad()
    p.step()
    for _ in range(20):
        p.press("speed_up")
    assert p.logic.speed_limit == pytest.approx(C.speed_max)
    assert p.step(throttle=FULL).twist[0] == pytest.approx(C.speed_max)
    for _ in range(20):
        p.press("speed_down")
    assert p.logic.speed_limit == pytest.approx(C.speed_step)


def test_mode_buttons_and_spin_on_the_spot():
    p = Pad()
    p.step()
    assert p.press("mode_four_wheel").requests == ["four_wheel"]
    assert p.press("mode_on_the_spot").requests == ["on_the_spot"]
    assert p.logic.mode == "car"                           # changes only when vehicle_control confirms
    p.logic.set_vehicle_mode("on_the_spot")
    vx, w = p.step(throttle=FULL, steer=-1.0).twist        # stick right + R2: spin right
    assert vx == 0.0 and w == pytest.approx(-C.max_spin_rate * C.speed_start / C.speed_max)
    assert p.press("mode_car").requests == ["car"]


def test_enable_disable_stop_buttons():
    p = Pad()
    p.step()
    assert p.press("enable").requests == ["enable"]
    assert p.press("disable").requests == ["disable"]
    p.step(throttle=FULL)
    out = p.step(throttle=FULL, stop=1)
    assert out.requests == ["stop_all", "disable"] and out.twist == (0.0, 0.0)
    p.step(throttle=FULL, stop=0)
    assert p.step(throttle=FULL).twist in (None, (0.0, 0.0))   # trigger must be released after STOP


def test_controller_lost_stops_then_stays_silent():
    p = Pad()
    p.step()
    p.step(throttle=FULL)
    p.t += 1.0
    out = p.logic.step(p.t)                                # no input for 1 s
    assert out.twist == (0.0, 0.0)
    assert out.requests == ["disable"]                     # decided 2026-10-12: brakes on, Options again
    p.logic.mark_disconnected()
    outs = [p.logic.step(p.t + 0.05 * i) for i in range(1, 40)]
    assert not any(o.requests for o in outs)               # disabled once, not again and again
    twists = [o.twist for o in outs]
    assert twists.count((0.0, 0.0)) <= 3 and twists[-1] is None    # no endless zeros


def test_no_commands_before_a_controller_is_connected():
    logic = TeleopLogic()
    assert all(logic.step(10.0 + 0.05 * i).twist is None for i in range(40))


def test_button_held_while_connecting_does_nothing():
    p = Pad()
    p.buttons[C.button_enable] = 1
    assert p.step().requests == []                         # held at connect: ignored
    p.step(enable=0)
    assert p.step(enable=1).requests == ["enable"]


def test_dpad_moves_the_lift_and_release_holds():
    p = Pad()
    p.step()
    assert p.step(dpad_vertical=1.0).lift_mm is None       # no lift feedback yet: nothing sent
    p.logic.set_lift_feedback(200.0, p.t)
    assert p.step(dpad_vertical=1.0).lift_mm == pytest.approx(200.0 + C.lift_step_mm)
    assert p.step(dpad_vertical=-1.0).lift_mm == pytest.approx(200.0 - C.lift_step_mm)
    p.logic.set_lift_feedback(190.0, p.t)
    assert p.step(dpad_vertical=0.0).lift_mm == pytest.approx(190.0)   # released: stop here
    assert p.step().lift_mm is None
    p.logic.set_lift_feedback(125.0, p.t)
    assert p.step(dpad_vertical=-1.0).lift_mm == pytest.approx(C.lift_min_mm)   # range kept
    p.logic.set_lift_feedback(100.0, p.t)                  # below the allowed range
    p.step(dpad_vertical=0.0)
    assert p.step(dpad_vertical=-1.0).lift_mm is None      # down: never sends an "up" target
    assert p.step(dpad_vertical=1.0).lift_mm == pytest.approx(C.lift_min_mm)    # up: back into range
    p.t += 2.0                                             # feedback now stale
    assert p.step(dpad_vertical=1.0).lift_mm is None


def test_share_needs_r2_released_before_driving_again():
    p = Pad()
    p.step()
    p.step(throttle=FULL)
    out = p.step(throttle=FULL, disable=1)
    assert out.requests == ["disable"] and out.twist == (0.0, 0.0)
    for _ in range(5):
        assert p.step(throttle=FULL, disable=0).twist in (None, (0.0, 0.0))
    p.step(throttle=RELEASED)
    assert p.step(throttle=FULL).twist[0] > 0


def test_dpad_held_while_connecting_does_nothing():
    p = Pad()
    p.logic.set_lift_feedback(200.0, p.t + 0.05)
    p.axes[C.axis_dpad_vertical] = 1.0
    assert p.step().lift_mm is None
    p.logic.set_lift_feedback(200.0, p.t)
    p.step(dpad_vertical=0.0)
    assert p.step(dpad_vertical=1.0).lift_mm == pytest.approx(200.0 + C.lift_step_mm)


def test_missing_trigger_axis_never_arms():
    """Audit B1: an empty/short joy message used to count as 'trigger released' and arm R2."""
    logic = TeleopLogic()
    t = 10.0
    logic.update_input([], [], t)                          # connected, no state yet
    logic.step(t)
    axes = [0.0] * 8
    axes[C.axis_brake], axes[C.axis_throttle] = RELEASED, FULL   # R2 held all along
    for _ in range(5):
        t += 0.05
        logic.update_input(axes, [0] * 13, t)
        assert logic.step(t).twist is None                 # must be released first


def test_stop_and_options_together_stop():
    """Audit B2: STOP pressed in the same cycle as Options must not be undone by the enable."""
    p = Pad()
    p.step()
    out = p.step(stop=1, enable=1)
    assert "stop_all" in out.requests and "enable" not in out.requests


def test_js_reader_connected_only_with_a_complete_state(tmp_path):
    """Audit B1/B3: connected only after the initial events, and never while the thread is dead."""
    import os
    import struct
    import time
    from ps4_teleop.js_reader import JS_EVENT_AXIS, JS_EVENT_FORMAT, JS_EVENT_INIT, JsReader
    fifo = str(tmp_path / "js0")
    os.mkfifo(fifo)
    reader = JsReader(fifo)
    reader.start()
    writer = os.open(fifo, os.O_WRONLY)                    # opens once the reader has opened it
    try:
        time.sleep(0.2)
        assert reader.snapshot()[0] is False               # opened, no events yet: not connected
        os.write(writer, b"".join(struct.pack(JS_EVENT_FORMAT, 0, -32767, JS_EVENT_AXIS | JS_EVENT_INIT, n)
                                  for n in range(8)))
        deadline = time.monotonic() + 2
        while not reader.snapshot()[0] and time.monotonic() < deadline:
            time.sleep(0.02)
        connected, axes, _ = reader.snapshot()
        assert connected and len(axes) == 8
    finally:
        reader.stop()
        os.close(writer)
    assert reader.snapshot()[0] is False                   # thread gone: no frozen input


def test_quick_tap_between_two_steps_is_not_lost():
    """Audit 2026-10-12 (C-H1): press + release of STOP between two 50 ms steps was never seen."""
    p = Pad()
    p.step()
    p.logic.update_input(p.axes, [1 if i == C.button_stop else 0 for i in range(13)], p.t + 0.01)
    p.logic.update_input(p.axes, [0] * 13, p.t + 0.02)                  # released before the step
    p.t += 0.05
    out = p.logic.step(p.t)
    assert "stop_all" in out.requests and "disable" in out.requests
    assert "stop_all" not in p.step().requests                          # once only


def test_device_reader_keeps_a_quick_tap():
    from ps4_teleop.js_reader import JS_EVENT_BUTTON, JsReader
    r = JsReader("/nonexistent")
    r.state.apply(1, JS_EVENT_BUTTON, C.button_stop)
    r.state.apply(0, JS_EVENT_BUTTON, C.button_stop)
    assert r.snapshot()[2][C.button_stop] == 1
    assert r.snapshot()[2][C.button_stop] == 0


def test_r2_held_while_enabling_does_not_drive():
    """Audit C-L8: R2 held while pressing Options drove off right after the enable."""
    p = Pad()
    p.step()
    p.step(throttle=FULL)
    out = p.step(enable=1)
    assert "enable" in out.requests
    assert p.step(enable=0).twist in (None, (0.0, 0.0))
    assert p.step().twist in (None, (0.0, 0.0))                         # still held: nothing
    p.step(throttle=RELEASED)
    assert p.step(throttle=FULL).twist[0] == pytest.approx(C.speed_start)
