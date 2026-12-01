"""Vehicle controller: one drive command -> 4 wheel speeds + 4 steering angles.

Pure Python, no ROS; ``vehicle_control_node.py`` is the ROS 2 wrapper.
Re-implements the old nexus_base_controller (base_controller_real.cpp, _inphase.cpp,
_outphase.cpp, kinematic_base.cpp) with known issues fixed:
  K-02 each wheel gets its own speed in a curve (old: all wheels the same)
  K-03 angular.z is always a yaw rate in rad/s (old: a steering angle in one mode)
  K-04 speed, acceleration and steering-rate limits
  K-17 steering angles the actuators cannot reach are never sent (curve made wider)

Drive modes (chosen with a service, PS4 Triangle / Square / Cross):
  car          front wheels steer, rear wheels straight (old "in-phase"; the old code steered the REAR
               wheels when reversing, this one always the front wheels, like a car: D15)
  four_wheel   front and rear steer opposite ways, tighter curves (old "out-phase")
  on_the_spot  wheels at about +-52 deg, the robot turns around its centre; linear.x ignored

How a command becomes wheel commands (every 50 ms):
  1. latest command (linear.x = vx, angular.z = w), or 0 if older than 1 s (old timeout);
  2. car / four_wheel: the command is split into a SPEED (vx) and a CURVE (curvature
     k = w / vx, 1 / turning radius). The steering angles depend only on the curve, the
     wheel speeds on speed and curve. So:
       - speed follows the command at ``max_linear_accel`` (never held back by steering);
       - the curve follows the command only as fast as the steering may move
         (``max_steering_rate``) and only inside the limits (car: inner front wheel
         <= 0.33 rad; four_wheel: radius >= 5.5 m; every wheel inside its stroke;
         yaw rate <= ``max_yaw_rate``);
       - when the command stops, the robot slows down ALONG its current curve (no swerving),
         and reversing with the same stick keeps the same curve, like a car;
     on_the_spot: the yaw rate follows the command at ``max_yaw_accel``;
  3. all four wheel speeds are scaled together so none exceeds ``max_wheel_speed_rad_s``;
  4. "alignment gate": if a measured steering angle lags the command by more than 0.05 rad,
     the wheel speeds are reduced (to 0 at 0.15 rad), so wheels do not push against wheels
     that are still turning. Speed ramp and gate share ONE budget: the robot's speed (or spin
     rate on the spot) changes by at most ``max_linear_accel`` (``max_yaw_accel``) in total.
     (A curve that tightens or widens still changes single wheel speeds a little.);
  5. while the driver reports that motion is not allowed (not enabled, STOP, fault), the
     outputs are held at speed 0, so driving starts again from 0 after enable.

A mode change is done safely, as the old modifyCommands: STOPPING (slow down in the old
mode until every wheel reports stopped) -> ALIGNING (steer to the new mode with speed 0
until every steering angle is within 0.05 rad) -> done.
"""

import math
from dataclasses import dataclass, field

from ..driver.config import STEERING_POLARITY, STEERING_STROKE_MM, WHEELS
from ..driver.conversions import steering_angle_limits
from . import kinematics as kin

NONE, STOPPING, ALIGNING = "NONE", "STOPPING", "ALIGNING"

# fixed values of the old base controller
COMMAND_TIMEOUT_S = 1.0          # no command this long -> 0 (base_controller_real.cpp:389-393)
CAR_MAX_STEERING_ANGLE = 0.33    # inner front wheel, rad (old in-phase clamp)
FOUR_WHEEL_MIN_RADIUS = 5.5      # m (old min_curvature_radius)
STOPPED_RAD_S = 0.01             # wheel speed counted as stopped, rad/s (old STOP_* states, base_controller_real.cpp:61)
STEERING_TOLERANCE_RAD = 0.05    # steering "arrived" (old modifyCommands)
GATE_FULL_STOP_RAD = 0.15        # steering lag at which the wheel speeds reach 0
TRANSITION_TIMEOUT_S = 15.0      # report a mode change that takes longer (old 15 s)
FEEDBACK_TIMEOUT_S = 0.5         # older wheel feedback is not used


@dataclass
class VehicleParams:
    """Settings of the vehicle_control node (the ones that are parameters)."""

    geometry: kin.Geometry = field(default_factory=kin.Geometry)
    default_mode: str = kin.CAR
    max_linear_speed: float = 0.5     # m/s, hard limit
    max_linear_accel: float = 0.15    # m/s^2 (the drives' own ramp 0x6083 = 500 rpm/s is about 0.14)
    max_yaw_rate: float = 0.2         # rad/s, hard limit
    max_yaw_accel: float = 0.2        # rad/s^2 (on the spot)
    max_steering_rate: float = 0.35   # rad/s per wheel
    max_wheel_speed_rad_s: float = 1.5  # same limit as the driver (shared setting)
    steering_offsets_rad: dict = field(default_factory=lambda: {"fr": -0.03, "fl": 0.0, "bl": 0.02, "br": 0.02})

    def angle_limits(self):
        """Steering range of each wheel = the 0-300 mm actuator stroke (same formula as the driver)."""
        return {w: steering_angle_limits(STEERING_POLARITY[w], self.steering_offsets_rad[w], STEERING_STROKE_MM)
                for w in WHEELS}


class VehicleController:
    """Modes, limits, transitions and odometry (no ROS)."""

    def __init__(self, params=None, log=None):
        self.p = params or VehicleParams()
        if self.p.default_mode not in kin.MODES:
            raise ValueError(f"default_mode must be one of {kin.MODES}")
        self._log = log or (lambda level, text: None)
        self.limits = self.p.angle_limits()
        self.requested_mode = self.active_mode = self.p.default_mode
        self.transition = NONE
        self.transition_target = None
        self.transition_started = None
        self.transition_error = ""
        self.cmd_vx = self.cmd_w = 0.0
        self.cmd_time = None
        self.motion_allowed = True        # from the driver (/wheel_driver/motion_allowed)
        self.out_vx = 0.0                 # commanded speed now (m/s)
        self.out_k = 0.0                  # commanded curve now (1/m), car and four_wheel
        self.out_w = 0.0                  # commanded yaw rate now (rad/s)
        self.out_angles = {w: 0.0 for w in WHEELS}
        self.out_speeds = {w: 0.0 for w in WHEELS}
        self.gate = 1.0
        self.feedback = {w: {"speed": None, "speed_t": None, "angle": None, "angle_t": None} for w in WHEELS}
        self.pose = [0.0, 0.0, 0.0]
        self._last_step = None
        self._last_odom = None
        self._gate_low_since = None
        self._eff_prev = 0.0               # robot speed actually commanded last cycle (after scale and gate)
        self._throttle = {}
        if self.active_mode == kin.ON_THE_SPOT:
            self.out_angles = self._angles(kin.ON_THE_SPOT, 0.0)

    # ------------------------------------------------------------------ inputs
    def set_twist(self, vx, w, now):
        """Drive command: vx m/s (+ forward), w rad/s yaw rate (+ = turn left)."""
        if math.isfinite(vx) and math.isfinite(w):
            self.cmd_vx, self.cmd_w, self.cmd_time = float(vx), float(w), now

    def set_motion_allowed(self, allowed):
        """From the driver: False while the drives are off, stopped or in fault."""
        self.motion_allowed = bool(allowed)

    def request_mode(self, mode):
        """'car', 'four_wheel' or 'on_the_spot'. Returns (ok, message)."""
        if mode not in kin.MODES:
            return False, f"unknown mode {mode!r}"
        self.requested_mode = mode
        text = f"mode {mode}" + ("" if mode == self.active_mode else
                                 ": the robot stops, the wheels steer to the new position, then it drives again")
        self._log("info", "[vehicle] " + text)
        return True, text

    def set_wheel_feedback(self, wheel, now, speed_rad_s=None, angle_rad=None):
        fb = self.feedback[wheel]
        if speed_rad_s is not None and math.isfinite(speed_rad_s):
            fb["speed"], fb["speed_t"] = speed_rad_s, now
        if angle_rad is not None and math.isfinite(angle_rad):
            fb["angle"], fb["angle_t"] = angle_rad, now

    # ------------------------------------------------------------------ helpers
    def _log_throttled(self, key, level, text, now, period=5.0):
        if now - self._throttle.get(key, -1e9) >= period:
            self._throttle[key] = now
            self._log(level, "[vehicle] " + text)

    def _fresh(self, wheel, what, now):
        fb = self.feedback[wheel]
        t = fb[what + "_t"]
        return None if t is None or now - t > FEEDBACK_TIMEOUT_S else fb[what]

    def _body(self, mode, vx, k):
        """Body motion for speed vx and curve k (car: rear axle without side slip)."""
        if mode == kin.CAR:
            return kin.car_body(self.p.geometry, vx, vx * k)
        return kin.four_wheel_body(vx, vx * k)

    def _angles(self, mode, k):
        """Steering angles of a mode; for car / four_wheel they depend only on the curve k."""
        if mode == kin.ON_THE_SPOT:
            return {w: c.angle for w, c in kin.on_the_spot_wheels(self.p.geometry, 1.0).items()}
        return {w: c.angle for w, c in kin.wheels_from_body(self.p.geometry, *self._body(mode, 1.0, k)).items()}

    def _speeds(self, mode, vx, k):
        """Wheel ground speeds (m/s) for speed vx and curve k (signs follow the steering angles)."""
        if abs(vx) < 1e-9:
            return {w: 0.0 for w in WHEELS}
        return {w: c.speed for w, c in kin.wheels_from_body(self.p.geometry, *self._body(mode, vx, k)).items()}

    def _fits(self, angles):
        return all(self.limits[w][0] - 1e-9 <= a <= self.limits[w][1] + 1e-9 for w, a in angles.items())

    def _curve_limit(self, mode):
        """Largest |k| of a mode: car = inner front wheel at 0.33 rad, four_wheel = radius 5.5 m."""
        if mode == kin.CAR:
            return kin.max_yaw_rate_car(self.p.geometry, 1.0, CAR_MAX_STEERING_ANGLE)
        return kin.max_yaw_rate_four_wheel(1.0, FOUR_WHEEL_MIN_RADIUS)

    def _curve_target(self, mode, vx_cmd, w_cmd, vx_now):
        """Curve wanted by the command, inside all limits (keeps the current curve when vx_cmd = 0)."""
        if abs(vx_cmd) < 1e-3 or (abs(vx_now) > 1e-3 and (vx_cmd > 0) != (vx_now > 0)):
            k = self.out_k     # standing, stopping, or still rolling the other way: keep the curve (no swerve)
        else:
            k = w_cmd / vx_cmd
        k_max = self._curve_limit(mode)
        if abs(vx_now) > 1e-3:
            k_max = min(k_max, self.p.max_yaw_rate / abs(vx_now))
        k = max(-k_max, min(k_max, k))
        while not self._fits(self._angles(mode, k)) and abs(k) > 1e-4:   # stroke limits (K-17)
            k *= 0.9
        return k if self._fits(self._angles(mode, k)) else 0.0

    def _rate_limited_curve(self, mode, k_target, max_step):
        """Move the curve toward k_target only as far as the steering may turn this cycle."""
        def change(k):
            angles = self._angles(mode, k)
            return max(abs(angles[w] - self.out_angles[w]) for w in WHEELS)

        if change(k_target) <= max_step + 1e-9:
            return k_target
        lo, hi = 0.0, 1.0                          # bisection on the fraction of the way
        for _ in range(16):
            mid = 0.5 * (lo + hi)
            if change(self.out_k + (k_target - self.out_k) * mid) <= max_step + 1e-9:
                lo = mid
            else:
                hi = mid
        return self.out_k + (k_target - self.out_k) * lo

    # ------------------------------------------------------------------ main step
    def step(self, now):
        """This cycle's commands: dict wheel -> (steering angle rad, wheel speed rad/s)."""
        dt = 0.0 if self._last_step is None else max(0.0, min(0.5, now - self._last_step))
        self._last_step = now
        p = self.p
        # 1. command (0 after the timeout, and 0 while the driver does not allow motion)
        if self.cmd_time is None or now - self.cmd_time > COMMAND_TIMEOUT_S:
            if self.cmd_time is not None and (self.cmd_vx or self.cmd_w):
                self._log("warning", f"[vehicle] no drive command for {COMMAND_TIMEOUT_S} s: stopping")
                self.cmd_vx = self.cmd_w = 0.0     # logged once per timeout, not again until a new command
            vx, w = 0.0, 0.0
        else:
            vx, w = self.cmd_vx, self.cmd_w
        if not self.motion_allowed:
            vx, w = 0.0, 0.0
            self.out_vx = self.out_w = 0.0         # drives are off: restart from 0 after enable
        if abs(vx) > p.max_linear_speed:
            # too fast: slow down but keep the curve the command asks for (k = w / vx)
            f = p.max_linear_speed / abs(vx)
            vx, w = vx * f, w * f
        # w is limited in each mode (on the spot: max_yaw_rate; car / four_wheel: in _curve_target)
        mode = self.requested_mode
        # 2. mode change in progress?
        if mode != self.active_mode:
            return self._transition_step(now, dt, mode, vx, w)
        self.transition, self.transition_error = NONE, ""
        # 3. speed and curve (or yaw rate on the spot)
        # Wheels not yet where this mode needs them (e.g. a mode change cancelled half-way)?
        # Then steer there first with speed 0, before driving.
        if max(abs(self._angles(mode, self.out_k)[k] - self.out_angles[k]) for k in WHEELS) > STEERING_TOLERANCE_RAD:
            self.out_vx = self.out_w = 0.0
            self._log_throttled("realign", "info", "wheels steering back into position before driving", now)
            return self._finish(now, dt, self._angles(mode, self.out_k), {k: 0.0 for k in WHEELS})
        if mode == kin.ON_THE_SPOT:
            self.out_vx = 0.0
            w = max(-p.max_yaw_rate, min(p.max_yaw_rate, w))
            self.out_w = _ramp(self.out_w, w, p.max_yaw_accel * dt)
            wheels = kin.on_the_spot_wheels(p.geometry, self.out_w)
            return self._finish(now, dt, {k: c.angle for k, c in wheels.items()},
                                {k: c.speed for k, c in wheels.items()}, self.out_w, p.max_yaw_accel)
        self.out_vx = _ramp(self.out_vx, vx, p.max_linear_accel * dt)
        k_target = self._curve_target(mode, vx, w, self.out_vx)
        self.out_k = self._rate_limited_curve(mode, k_target, p.max_steering_rate * dt)
        self.out_w = self.out_vx * self.out_k
        return self._finish(now, dt, self._angles(mode, self.out_k), self._speeds(mode, self.out_vx, self.out_k),
                            self.out_vx, p.max_linear_accel)

    def _transition_step(self, now, dt, mode, vx, w):
        p = self.p
        if self.transition_target != mode or self.transition == NONE:
            self.transition, self.transition_target = STOPPING, mode
            self.transition_started, self.transition_error = now, ""
            self._log("info", f"[vehicle] mode change {self.active_mode} -> {mode}: stopping")
        zero = {k: 0.0 for k in WHEELS}
        if now - self.transition_started > TRANSITION_TIMEOUT_S and not self.transition_error:
            self.transition_error = (f"mode change to {mode} not finished after {TRANSITION_TIMEOUT_S:.0f} s "
                                     f"(still {self.transition}): check the wheel/steering feedback")
            self._log("error", "[vehicle] " + self.transition_error)
        if self.transition == STOPPING:
            # slow down in the OLD mode, along the current curve, then wait until every wheel reports stopped
            if self.active_mode == kin.ON_THE_SPOT:
                self.out_w = _ramp(self.out_w, 0.0, p.max_yaw_accel * dt)
                wheels = kin.on_the_spot_wheels(p.geometry, self.out_w)
                angles, speeds = {k: c.angle for k, c in wheels.items()}, {k: c.speed for k, c in wheels.items()}
                body, accel = self.out_w, p.max_yaw_accel
            else:
                self.out_vx = _ramp(self.out_vx, 0.0, p.max_linear_accel * dt)
                self.out_w = self.out_vx * self.out_k
                angles = self._angles(self.active_mode, self.out_k)
                speeds = self._speeds(self.active_mode, self.out_vx, self.out_k)
                body, accel = self.out_vx, p.max_linear_accel
            measured = [self._fresh(k, "speed", now) for k in WHEELS]
            if self.out_vx == 0.0 and self.out_w == 0.0 and \
                    all(s is not None and abs(s) < STOPPED_RAD_S for s in measured):
                self.transition = ALIGNING
                self._log("info", "[vehicle] stopped: steering to the new position")
            return self._finish(now, dt, angles, speeds, body, accel)
        # ALIGNING: steer to the new mode's angles with speed 0
        self.out_vx = self.out_w = 0.0
        if mode == kin.ON_THE_SPOT:
            k_new = 0.0
        else:
            k_new = self._curve_target(mode, vx, w, 0.0) if abs(vx) > 1e-3 else 0.0
        target = self._angles(mode, k_new)
        result = self._finish(now, dt, target, zero)
        measured = [self._fresh(k, "angle", now) for k in WHEELS]
        if all(a is not None for a in measured) and \
                max(abs(target[k] - a) for k, a in zip(WHEELS, measured)) < STEERING_TOLERANCE_RAD and \
                all(abs(self.out_angles[k] - target[k]) < 1e-6 for k in WHEELS):
            self._log("info", f"[vehicle] mode change done: {self.active_mode} -> {mode}")
            self.active_mode, self.transition, self.transition_target = mode, NONE, None
            self.out_k = k_new
        return result

    def _finish(self, now, dt, angles, speeds, body=0.0, accel=0.0):
        """Steering-rate limit, common wheel speed limit, alignment gate, m/s -> rad/s.

        body: the robot's ramped speed (m/s) or spin rate (rad/s, on the spot) behind ``speeds``;
        accel: its limit. The gate may only change the robot's real speed inside that same limit."""
        p = self.p
        lag, lag_wheel = 0.0, ""
        for k in WHEELS:
            self.out_angles[k] = _ramp(self.out_angles[k], angles[k], p.max_steering_rate * dt)
            fb = self._fresh(k, "angle", now)
            if fb is not None and abs(self.out_angles[k] - fb) > lag:
                lag, lag_wheel = abs(self.out_angles[k] - fb), k
        r = p.geometry.wheel_radius
        fastest = max(abs(v) for v in speeds.values())
        scale = min(1.0, p.max_wheel_speed_rad_s * r / fastest) if fastest > 0 else 1.0
        gate_target = max(0.0, min(1.0, (GATE_FULL_STOP_RAD - lag) / (GATE_FULL_STOP_RAD - STEERING_TOLERANCE_RAD)))
        # One budget for ramp + gate: the robot's real speed (body x scale x gate) moves toward its
        # target by at most accel x dt per cycle, whichever of the two causes the change.
        base = body * scale
        if abs(base) < 1e-9 or dt <= 0:
            self.gate = gate_target
            self._eff_prev = 0.0
        else:
            eff = _ramp(self._eff_prev, base * gate_target, accel * dt)
            self.gate = max(0.0, min(1.0, eff / base))
            self._eff_prev = base * self.gate
        if gate_target < 0.99 and fastest > 0:
            self._gate_low_since = self._gate_low_since or now
            if now - self._gate_low_since > 2.0:
                self._log_throttled("gate", "warning",
                                    f"steering {lag_wheel} lags {lag:.2f} rad behind the command: wheel speeds "
                                    f"reduced to {self.gate:.0%}. Steering actuator slow, stuck or offset wrong?", now)
        else:
            self._gate_low_since = None
        out = {}
        for k in WHEELS:
            self.out_speeds[k] = speeds[k] * scale * self.gate
            out[k] = (self.out_angles[k], self.out_speeds[k] / r)
        return out

    # ------------------------------------------------------------------ odometry
    def update_odometry(self, now):
        """Integrate the pose from the wheel feedback. Returns (x, y, theta, vx, vy, w) or None."""
        r = self.p.geometry.wheel_radius
        meas = {}
        for k in WHEELS:
            s, a = self._fresh(k, "speed", now), self._fresh(k, "angle", now)
            if s is not None and a is not None:
                meas[k] = (a, s * r)
        fit = kin.odometry_fit(self.p.geometry, meas)
        dt = 0.0 if self._last_odom is None else max(0.0, min(0.5, now - self._last_odom))
        self._last_odom = now
        if fit is None:
            return None
        vx, vy, w = fit
        th_mid = self.pose[2] + 0.5 * w * dt
        self.pose[0] += (vx * math.cos(th_mid) - vy * math.sin(th_mid)) * dt
        self.pose[1] += (vx * math.sin(th_mid) + vy * math.cos(th_mid)) * dt
        self.pose[2] = math.atan2(math.sin(self.pose[2] + w * dt), math.cos(self.pose[2] + w * dt))
        return (*self.pose, vx, vy, w)

    def status(self, now):
        age = None if self.cmd_time is None else round(now - self.cmd_time, 2)
        return {"mode": self.active_mode, "requested_mode": self.requested_mode,
                "transition": self.transition, "transition_error": self.transition_error,
                "motion_allowed": self.motion_allowed,
                "command": {"vx": self.cmd_vx, "w": self.cmd_w, "age_s": age},
                "output": {"vx": round(self.out_vx, 3), "w": round(self.out_w, 3), "curve": round(self.out_k, 4)},
                "angles_rad": {k: round(a, 3) for k, a in self.out_angles.items()},
                "speeds_m_s": {k: round(s, 3) for k, s in self.out_speeds.items()},
                "alignment_gate": round(self.gate, 2),
                "pose": [round(v, 3) for v in self.pose]}


def _ramp(current, target, max_step):
    """Move ``current`` toward ``target`` by at most ``max_step``."""
    if max_step <= 0:
        return current
    return min(target, current + max_step) if target > current else max(target, current - max_step)
