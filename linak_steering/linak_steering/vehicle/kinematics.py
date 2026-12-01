"""Vehicle kinematics of the Nexus V3 (pure Python, no ROS).

Robot frame: x forward, y left, z up; origin at the centre of the four wheels
(``base_footprint``). Angles: + = counter-clockwise (to the left). Wheel
positions (old ``kinematic_base.cpp`` signs):
  fl (+ox, +oy), fr (+ox, -oy), bl (-ox, +oy), br (-ox, -oy)
ox = half wheelbase (1.329 m), oy = half track = 1.14138 - 0.036688 x wheel_increments.

Every mode computes the body motion (vx, vy, w) at the origin and then each
wheel's velocity as a rigid body:   v_i = (vx - w * y_i,  vy + w * x_i)
The steering angle is the direction of v_i and the wheel speed its length.
So inner and outer wheels get DIFFERENT speeds in a curve (fixes issue K-02:
the old in-phase mode gave every wheel vx / cos(angle)), and the odometry fit
of the commanded wheel set returns exactly the commanded motion.

Modes
- CAR (old "in-phase" with inphase_multiplier 2): rear wheels straight, turning
  centre on the rear-axle line. Input is a yaw rate (REP 103, fixes K-03);
  the body then also has vy = w * ox at the centre (the rear axle has no side
  slip).
- FOUR_WHEEL (old "out-phase"): front and rear steer in opposite directions,
  turning centre on the y axis (vy = 0); radius >= min_turn_radius (old 5.5 m).
- ON_THE_SPOT: vx = vy = 0, wheels at +-atan(ox / oy) (52.2 deg on V3-6),
  speed w * sqrt(ox^2 + oy^2) (old turnOnTheSpot).
Angles are wrapped to +-90 deg with the speed sign flipped, as the old
``forwardKinematics`` did.
"""

import math
from dataclasses import dataclass

from ..driver.config import WHEELS
CAR = "car"
FOUR_WHEEL = "four_wheel"
ON_THE_SPOT = "on_the_spot"
MODES = (CAR, FOUR_WHEEL, ON_THE_SPOT)


@dataclass
class Geometry:
    """Wheel layout. Defaults: robot V3-6."""

    half_wheelbase: float = 1.32898775148              # ox, old caster_x
    half_track_90in: float = 1.14138470412             # half of 90 in
    track_reduction_per_increment: float = 0.036688    # m per wheel increment and side
    wheel_increments: int = 3                          # V3-6 configurator value (the old launch default is 0)
    wheel_radius: float = 0.395                        # V3-6 config (launch 0.385, code 0.404)

    @property
    def ox(self):
        """Half wheelbase (m)."""
        return self.half_wheelbase

    @property
    def oy(self):
        """Half track (m)."""
        return self.half_track_90in - self.track_reduction_per_increment * self.wheel_increments

    def wheel_position(self, wheel):
        """(x, y) of a wheel's steering axis in the robot frame."""
        sx = 1.0 if wheel in ("fr", "fl") else -1.0
        sy = 1.0 if wheel in ("fl", "bl") else -1.0
        return sx * self.ox, sy * self.oy

    def on_the_spot_angle(self):
        """|steering angle| for rotation on the spot: atan(ox / oy)."""
        return math.atan2(self.ox, self.oy)


@dataclass
class WheelCommand:
    """Steering angle (rad) and wheel ground speed (m/s) for one wheel."""

    angle: float
    speed: float


def _wrap(angle, speed):
    """Keep the angle within +-90 deg by flipping the speed (old forwardKinematics)."""
    half_pi = math.pi / 2
    if angle > half_pi:
        return angle - math.pi, -speed
    if angle < -half_pi:
        return angle + math.pi, -speed
    return angle, speed


def wheels_from_body(geom, vx, vy, w, eps=1e-9):
    """Rigid-body wheel commands for the body motion (vx, vy, w); a wheel that does not move gets angle 0."""
    out = {}
    for wheel in WHEELS:
        x, y = geom.wheel_position(wheel)
        wx = vx - w * y
        wy = vy + w * x
        speed = math.hypot(wx, wy)
        if speed < eps:
            out[wheel] = WheelCommand(0.0, 0.0)
            continue
        angle, speed = _wrap(math.atan2(wy, wx), speed)
        out[wheel] = WheelCommand(angle, speed)
    return out


def car_body(geom, vx, w):
    """CAR mode: rear axle without side slip -> vy = w * ox (turning centre on the rear-axle line)."""
    return vx, w * geom.ox, w


def four_wheel_body(vx, w):
    """FOUR_WHEEL mode: turning centre on the y axis -> vy = 0."""
    return vx, 0.0, w


def on_the_spot_wheels(geom, w):
    """ON_THE_SPOT wheel set (also valid when w = 0: wheels at the rotation angles, speed 0)."""
    r = math.hypot(geom.ox, geom.oy)
    # Rigid body with vx = vy = 0: each wheel points across the line to the centre.
    out = {}
    for wheel in WHEELS:
        x, y = geom.wheel_position(wheel)
        angle = math.atan2(x, -y)          # direction of (-w y, w x) for w > 0
        angle, sign = _wrap(angle, 1.0)
        out[wheel] = WheelCommand(angle, sign * w * r)
    return out


def max_yaw_rate_car(geom, vx, max_inner_angle):
    """Largest |w| in CAR mode so the inner front wheel stays within max_inner_angle."""
    if abs(vx) < 1e-9:
        return 0.0
    big_l = 2.0 * geom.ox
    radius = big_l / math.tan(max_inner_angle) + geom.oy
    return abs(vx) / radius


def max_yaw_rate_four_wheel(vx, min_radius):
    """Largest |w| in FOUR_WHEEL mode for a turning radius >= min_radius (old 5.5 m)."""
    if min_radius <= 0:
        return float("inf")
    return abs(vx) / min_radius


def odometry_fit(geom, wheels):
    """Least-squares rigid-body motion from measured wheels (old kinematic_base.cpp:141-280).

    ``wheels``: dict wheel -> (angle rad, ground speed m/s) for the wheels with
    valid feedback (at least 3). Returns (vx, vy, w) at the robot centre.
    vx, vy = mean of the wheel velocity vectors;
    w = sum(x_i * vy_i - y_i * vx_i) / sum(x_i^2 + y_i^2).
    """
    if len(wheels) < 3:
        return None
    sx = sy = num = den = 0.0
    pts = []
    for wheel, (angle, speed) in wheels.items():
        x, y = geom.wheel_position(wheel)
        vxi = speed * math.cos(angle)
        vyi = speed * math.sin(angle)
        pts.append((x, y, vxi, vyi))
        sx += vxi
        sy += vyi
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    # with 4 symmetric wheels mx = my = 0; with 3 wheels use the centroid for the fit
    vx_c = sx / n
    vy_c = sy / n
    for x, y, vxi, vyi in pts:
        dx, dy = x - mx, y - my
        num += dx * (vyi - vy_c) - dy * (vxi - vx_c)
        den += dx * dx + dy * dy
    w = num / den if den > 0 else 0.0
    # move the centroid velocity to the robot origin
    vx = vx_c + w * my
    vy = vy_c - w * mx
    return vx, vy, w
