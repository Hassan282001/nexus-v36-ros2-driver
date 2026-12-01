"""PS4 (DualShock 4) teleop logic: pure Python, no ROS, no hardware.

Controls
  R2              drive forward; how far you press = how fast (up to the speed limit)
  L2              with R2: brake (speed 0).  Alone: reverse slowly (half the speed limit).
                  After braking, release L2 once before it reverses (so braking never turns into reversing)
  left stick      steer like a car: turning = speed x stick, so no turning while stopped.
                  In on-the-spot mode: stick left/right picks the spin direction, R2 the spin speed
  R1 / L1         speed limit up / down in steps (start 0.1 m/s, steps 0.05, 0.05 .. 0.5 m/s)
  Triangle        car mode            (front wheels steer)
  Square          four-wheel mode     (front and rear steer opposite ways, tighter curves)
  Cross           on-the-spot mode    (turn around the robot's centre)
  D-pad up/down   hold to raise / lower the frame (lift); release = stop
  Options         enable: drives on, brakes released (needed once before driving)
  Share           disable: wheels stop, brakes on, drives off (release R2 before driving again)
  Circle          STOP: everything stops at once and the drives are disabled

Safety, without a dead-man button:
  - Triggers released -> speed 0 is sent a few times, then nothing (vehicle_control slows the
    robot down at its deceleration limit; the controller and driver also have their own timeouts).
  - No controller data for 0.5 s (unplugged, joy_node stopped) -> speed 0 and disable (brakes on);
    press Options again after reconnecting. A Bluetooth link that
    drops is only noticed when Linux removes the controller (can take a few seconds): use the
    USB cable for first tests.
  - A trigger only counts after it has been seen released once. (joy reports an untouched trigger
    as 0.0 = "half pressed"; this avoids driving off at start-up or when the controller reconnects.)
  - A button that is already held when the controller (re)connects does nothing until pressed again.

Inputs follow sensor_msgs/Joy: sticks left/up = +1; triggers +1 released, -1 fully pressed;
d-pad up = +1 on axis 7.
"""

from dataclasses import dataclass, field

MODES = ("car", "four_wheel", "on_the_spot")


@dataclass
class TeleopConfig:
    """Button/axis numbers (DualShock 4 on Linux) and limits. Each field is a ROS parameter."""

    axis_steer: int = 0             # left stick, left = +1
    axis_brake: int = 2             # L2
    axis_throttle: int = 5          # R2
    axis_dpad_vertical: int = 7     # d-pad, up = +1
    button_mode_on_the_spot: int = 0   # Cross
    button_stop: int = 1               # Circle
    button_mode_car: int = 2           # Triangle
    button_mode_four_wheel: int = 3    # Square
    button_speed_down: int = 4         # L1
    button_speed_up: int = 5           # R1
    button_disable: int = 8            # Share
    button_enable: int = 9             # Options
    speed_start: float = 0.1        # m/s speed limit at start
    speed_step: float = 0.05        # m/s per R1 / L1 press
    speed_max: float = 0.5          # m/s highest speed limit (vehicle_control has its own hard limit)
    max_curvature: float = 0.18     # 1/m at full stick (0.18 = 5.5 m radius; car mode is limited further)
    max_spin_rate: float = 0.2      # rad/s on the spot at full R2 and the top speed limit
    lift_step_mm: float = 15.0      # how far ahead of the current height the lift target is set
    lift_min_mm: float = 120.0      # lift range (the driver checks it as well)
    lift_max_mm: float = 350.0
    stick_deadzone: float = 0.1
    trigger_deadzone: float = 0.05
    input_timeout_s: float = 0.5


@dataclass
class TeleopOutput:
    """What the node does this cycle."""

    twist: tuple = None                            # (vx m/s, w rad/s) to publish, or None
    lift_mm: float = None                          # lift target to publish, or None
    requests: list = field(default_factory=list)   # service names: enable, disable, stop_all, car, ...
    events: list = field(default_factory=list)     # (level, text) for the log


class TeleopLogic:
    """State of the PS4 teleop."""

    ZERO_REPEATS = 3

    def __init__(self, cfg=None):
        self.cfg = cfg or TeleopConfig()
        self.axes, self.buttons = [], []
        self._latched = []                # buttons pressed at any time since the last step
        self._prev_buttons = None         # None = just (re)connected: held buttons do not count
        self.input_time = None
        self.connected = False
        self.mode = "car"                 # updated from /vehicle_control/mode
        self.speed_limit = self.cfg.speed_start
        self.lift_feedback_mm = None      # mean of the four lift positions
        self.lift_feedback_time = None
        self._armed = {"throttle": False, "brake": False}
        self._zeros_left = 0
        self._moving = False
        self._lifting = 0                 # +1 raising, -1 lowering, 0 not
        self._braked = False              # L2 was used as a brake: no reverse until it is released
        self._was_fresh = False
        self._dpad_armed = False

    # ------------------------------------------------------------------ inputs
    def set_vehicle_mode(self, mode):
        """Drive mode reported by vehicle_control (/vehicle_control/mode). The teleop only changes
        its mode when vehicle_control confirms, so the two can never disagree for long."""
        if mode in MODES:
            self.mode = mode

    def set_lift_feedback(self, mm, now):
        self.lift_feedback_mm, self.lift_feedback_time = mm, now

    def update_input(self, axes, buttons, now):
        self.axes, self.buttons = list(axes), list(buttons)
        self.input_time, self.connected = now, True
        # remember every press until the next step: a quick tap (press + release between two 50 ms
        # steps, e.g. STOP in a hurry) must not be lost
        self._latched = [int(bool(b) or (i < len(self._latched) and self._latched[i]))
                         for i, b in enumerate(self.buttons)]

    def mark_alive(self, now):
        """Device reader: device open, nothing changed (still valid input)."""
        if self.connected:
            self.input_time = now

    def mark_disconnected(self):
        self.connected = False

    # ------------------------------------------------------------------ helpers
    def _pressed(self, index):
        """Pressed since the last step (a tap that is already released counts too)."""
        now_down = 0 <= index < len(self._latched) and bool(self._latched[index])
        was_down = 0 <= index < len(self._prev_buttons) and bool(self._prev_buttons[index])
        return now_down and not was_down

    def _axis(self, index, default=0.0):
        return float(self.axes[index]) if 0 <= index < len(self.axes) else default

    def _trigger(self, name, index):
        """Trigger travel 0 (released) .. 1 (fully pressed); 0 until seen released once.
        An axis the controller has not reported (yet) counts as unknown, never as released."""
        if not 0 <= index < len(self.axes):
            self._armed[name] = False
            return 0.0
        travel = min(1.0, max(0.0, (1.0 - self._axis(index)) / 2.0))
        if not self._armed[name]:
            self._armed[name] = travel < self.cfg.trigger_deadzone
            return 0.0
        return travel if travel >= self.cfg.trigger_deadzone else 0.0

    def _stop_motion(self, out, reason):
        if self._moving:
            out.events.append(("info", f"speed 0: {reason}"))
        self._moving = False
        self._zeros_left = self.ZERO_REPEATS

    # ------------------------------------------------------------------ main step
    def step(self, now):
        c, out = self.cfg, TeleopOutput()
        lift_fb = self.lift_feedback_mm if self.lift_feedback_time is not None and \
            now - self.lift_feedback_time <= 1.0 else None
        fresh = self.connected and self.input_time is not None and now - self.input_time <= c.input_timeout_s
        if not fresh:
            if self._was_fresh:                              # only once, when the controller is lost
                out.events.append(("error" if self._moving else "warning",
                                   "controller lost: stopping and disabling (press Options after reconnecting)"))
                self._stop_motion(out, "controller lost")
                out.requests.append("disable")               # decided 2026-10-12: brakes on until Options again
                if self._lifting:
                    out.lift_mm = self._hold_target(lift_fb)
            self._was_fresh = False
            self._lifting = 0
            self._armed = {"throttle": False, "brake": False}
            self._prev_buttons = None
            return self._zero(out)
        self._was_fresh = True
        if self._prev_buttons is None:                       # just (re)connected
            self._prev_buttons = list(self._latched)
            self._dpad_armed = False

        # buttons (act once per press)
        stop = self._pressed(c.button_stop)
        if stop:
            self._stop_motion(out, "STOP")
            self._armed = {"throttle": False, "brake": False}
            out.requests += ["stop_all", "disable"]
            out.events.append(("warning", "STOP: everything stops, drives disabled"))
        if self._pressed(c.button_enable) and not stop:      # STOP wins when both are pressed together
            out.requests.append("enable")
            self._armed = {"throttle": False, "brake": False}   # R2 held while enabling: release it first
        if self._pressed(c.button_disable):
            self._stop_motion(out, "disable")
            self._armed = {"throttle": False, "brake": False}   # release R2 before driving again
            out.requests.append("disable")
        for button, mode in ((c.button_mode_car, "car"), (c.button_mode_four_wheel, "four_wheel"),
                             (c.button_mode_on_the_spot, "on_the_spot")):
            if self._pressed(button):
                out.requests.append(mode)
        for button, step in ((c.button_speed_up, c.speed_step), (c.button_speed_down, -c.speed_step)):
            if self._pressed(button):
                self.speed_limit = round(min(c.speed_max, max(c.speed_step, self.speed_limit + step)), 3)
                out.events.append(("info", f"speed limit {self.speed_limit:.2f} m/s"))
        self._prev_buttons = list(self.buttons)
        self._latched = list(self.buttons)

        # lift: hold d-pad up/down. The target is always a little ahead of the current height in
        # the direction pressed (never the other way), inside lift_min_mm .. lift_max_mm.
        dpad = self._axis(c.axis_dpad_vertical)
        direction = 1 if dpad > 0.5 else -1 if dpad < -0.5 else 0
        if not self._dpad_armed:                             # held while connecting: ignore until released
            self._dpad_armed = direction == 0
            direction = 0
        if direction and lift_fb is not None:
            target = min(c.lift_max_mm, max(c.lift_min_mm, lift_fb + direction * c.lift_step_mm))
            if (target - lift_fb) * direction > 0:           # only if it moves the way pressed
                out.lift_mm = target
                self._lifting = direction
        elif self._lifting:
            out.lift_mm = self._hold_target(lift_fb)         # released: stop at the current height
            self._lifting = 0

        # driving
        throttle = self._trigger("throttle", c.axis_throttle)
        brake = self._trigger("brake", c.axis_brake)
        stick = self._axis(c.axis_steer)
        stick = 0.0 if abs(stick) <= c.stick_deadzone else \
            (abs(stick) - c.stick_deadzone) / (1.0 - c.stick_deadzone) * (1.0 if stick > 0 else -1.0)
        if throttle > 0 and brake > 0:
            self._braked = True
        elif brake == 0:
            self._braked = False
        vx = w = 0.0
        if self.mode == "on_the_spot":
            if throttle > 0 and brake == 0:
                w = throttle * stick * c.max_spin_rate * self.speed_limit / c.speed_max
        elif throttle > 0 and brake == 0:
            vx = throttle * self.speed_limit
        elif brake > 0 and throttle == 0 and not self._braked:
            vx = -brake * self.speed_limit * 0.5
        if vx or w:
            if self.mode != "on_the_spot":
                w = vx * stick * c.max_curvature           # car-like: turning follows the speed
            self._moving, self._zeros_left = True, 0
            out.twist = (vx, w)
            return out
        if self._moving:
            self._stop_motion(out, "triggers released")
        return self._zero(out)

    def _hold_target(self, lift_fb):
        """Lift target that stops it: the current height, kept inside the allowed range."""
        if lift_fb is None:
            return None
        return min(self.cfg.lift_max_mm, max(self.cfg.lift_min_mm, lift_fb))

    def _zero(self, out):
        if self._zeros_left > 0:
            self._zeros_left -= 1
            out.twist = (0.0, 0.0)
        return out
