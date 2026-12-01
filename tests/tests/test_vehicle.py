"""Vehicle kinematics in every mode (against the old base-controller formulas), odometry,
mode changes and limits of the vehicle controller."""

import math

import pytest

from linak_steering.vehicle import kinematics as k
from linak_steering.vehicle.controller import ALIGNING, NONE, STOPPING, VehicleController, VehicleParams

G = k.Geometry()


def _fit(ws):
    return k.odometry_fit(G, {w: (c.angle, c.speed) for w, c in ws.items()})


def test_geometry_v36():
    assert G.oy == pytest.approx(1.0313, abs=1e-4)            # track 2.063 m
    assert math.degrees(G.on_the_spot_angle()) == pytest.approx(52.19, abs=0.01)


def test_four_wheel_matches_old_outphase_formula():
    vx, w = 0.3, 0.05
    ws = k.wheels_from_body(G, *k.four_wheel_body(vx, w))
    fl_old = math.atan(G.ox * w / (vx - G.oy * w))           # base_controller_outphase.cpp
    br_old = math.atan(-G.ox * w / (vx + G.oy * w))
    assert ws["fl"].angle == pytest.approx(fl_old)
    assert ws["bl"].angle == pytest.approx(-fl_old)
    assert ws["br"].angle == pytest.approx(br_old)
    assert ws["fr"].angle == pytest.approx(-br_old)
    assert ws["fl"].speed == pytest.approx((vx - G.oy * w) / math.cos(fl_old))
    assert ws["br"].speed == pytest.approx((vx + G.oy * w) / math.cos(br_old))


def test_on_the_spot_matches_old_turn_on_the_spot():
    w = 0.1
    ws = k.on_the_spot_wheels(G, w)
    fl_a = math.atan(-G.ox / G.oy)
    fl_v = -G.oy * w / math.cos(fl_a)
    assert ws["fl"].angle == pytest.approx(fl_a) and ws["fl"].speed == pytest.approx(fl_v)
    assert ws["bl"].angle == pytest.approx(-fl_a) and ws["bl"].speed == pytest.approx(fl_v)
    assert ws["br"].angle == pytest.approx(fl_a) and ws["br"].speed == pytest.approx(-fl_v)
    assert ws["fr"].angle == pytest.approx(-fl_a) and ws["fr"].speed == pytest.approx(-fl_v)


def test_car_mode_rear_straight_and_per_wheel_speeds():
    vx, w = 0.3, 0.03
    ws = k.wheels_from_body(G, *k.car_body(G, vx, w))
    assert ws["bl"].angle == pytest.approx(0.0) and ws["br"].angle == pytest.approx(0.0)
    # K-02 fix: inner (left) wheels slower than outer when turning left
    assert ws["bl"].speed < ws["br"].speed and ws["fl"].speed < ws["fr"].speed
    # each wheel speed = yaw rate x distance to the turning centre
    radius = vx / w
    assert ws["bl"].speed == pytest.approx(w * (radius - G.oy))
    assert ws["fl"].speed == pytest.approx(w * math.hypot(2 * G.ox, radius - G.oy))
    # inner front angle as in the old in-phase code: atan(L / (R - B/2))
    assert ws["fl"].angle == pytest.approx(math.atan(2 * G.ox / (radius - G.oy)))


@pytest.mark.parametrize("body", [(0.3, 0.0, 0.0), (-0.2, 0.0, 0.0), (0.3, 0.0, 0.05), (0.25, 0.0, -0.04)])
def test_odometry_returns_commanded_motion_four_wheel(body):
    ws = k.wheels_from_body(G, *k.four_wheel_body(body[0], body[2]))
    vx, vy, w = _fit(ws)
    assert (vx, vy, w) == pytest.approx(body, abs=1e-9)


@pytest.mark.parametrize("vx,w", [(0.3, 0.03), (-0.2, 0.02), (0.15, -0.017)])
def test_odometry_returns_commanded_motion_car(vx, w):
    body = k.car_body(G, vx, w)
    assert _fit(k.wheels_from_body(G, *body)) == pytest.approx(body, abs=1e-9)


def test_odometry_on_the_spot_and_three_wheels():
    ws = k.on_the_spot_wheels(G, 0.08)
    assert _fit(ws) == pytest.approx((0.0, 0.0, 0.08), abs=1e-9)
    ws = k.wheels_from_body(G, *k.four_wheel_body(0.2, 0.03))
    del ws["br"]
    assert _fit(ws) == pytest.approx((0.2, 0.0, 0.03), abs=1e-9)
    assert k.odometry_fit(G, {"fr": (0, 1), "fl": (0, 1)}) is None


def test_car_yaw_limit_matches_inner_angle():
    w = k.max_yaw_rate_car(G, 0.15, 0.33)
    ws = k.wheels_from_body(G, *k.car_body(G, 0.15, w))
    assert ws["fl"].angle == pytest.approx(0.33)            # inner front wheel at the old 0.33 rad clamp


def test_angle_wrap():
    ws = k.wheels_from_body(G, -0.2, 0.0, 0.0)
    assert all(c.angle == pytest.approx(0.0) and c.speed == pytest.approx(-0.2) for c in ws.values())




# ------------------------------------------------------------------ controller (closed loop)
class Loop:
    """Feeds the controller's output back as wheel feedback (ideal actuators)."""

    def __init__(self, **kw):
        self.logs = []
        self.c = VehicleController(VehicleParams(**kw), log=lambda lvl, t: self.logs.append((lvl, t)))
        self.t = 100.0
        self.out = None

    def run(self, seconds, vx=0.0, w=0.0, feedback=True, command=True):
        for _ in range(int(round(seconds / 0.05))):
            self.t += 0.05
            if command:
                self.c.set_twist(vx, w, self.t)
            self.out = self.c.step(self.t)
            if feedback:
                for wh, (a, s) in self.out.items():
                    self.c.set_wheel_feedback(wh, self.t, speed_rad_s=s, angle_rad=a)
            self.odom = self.c.update_odometry(self.t)
        return self.out


def test_speed_and_accel_limits():
    lp = Loop(max_linear_speed=0.3, max_linear_accel=0.3)
    lp.run(0.5, vx=1.0)
    assert lp.c.out_vx == pytest.approx(0.15, abs=0.02)           # ramped
    lp.run(3.0, vx=1.0)
    assert lp.c.out_vx == pytest.approx(0.3)                      # capped (K-04)
    assert all(s == pytest.approx(0.3 / G.wheel_radius) for _a, s in lp.out.values())
    assert lp.odom[3] == pytest.approx(0.3, abs=1e-3)              # odometry sees it


def test_command_timeout_stops():
    lp = Loop()
    lp.run(3.0, vx=0.2)
    lp.run(3.0, command=False)                                   # 1 s timeout + 1.3 s at 0.15 m/s^2
    assert all(abs(s) < 1e-9 for _a, s in lp.out.values())
    lp.run(20.0, command=False)                                  # 2026-10-12: warned every 5 s forever
    assert sum("no drive command" in t for _l, t in lp.logs) == 1


def test_car_mode_cannot_turn_on_the_spot():
    lp = Loop()
    lp.run(2.0, w=0.1)                                            # pure rotation in car mode
    assert lp.c.active_mode == k.CAR and lp.c.transition == NONE  # no automatic mode change
    assert all(abs(s) < 1e-9 for _a, s in lp.out.values())


def test_on_the_spot_mode_sequence():
    lp = Loop()
    lp.run(3.0, vx=0.2)
    assert lp.c.request_mode("on_the_spot")[0]
    before = lp.out["fr"][1]
    lp.run(0.05, w=0.1)
    assert lp.c.transition == STOPPING
    assert 0 < lp.out["fr"][1] < before                          # slows down smoothly, no jump to 0
    lp.run(2.0, w=0.1)
    assert all(abs(s) < 1e-9 for _a, s in lp.out.values())       # stopped before steering
    lp.run(10.0, vx=0.3, w=0.1)                                    # linear.x is ignored in this mode
    assert lp.c.active_mode == k.ON_THE_SPOT and lp.c.transition == NONE
    assert abs(math.degrees(lp.out["fl"][0])) == pytest.approx(52.19, abs=0.1)
    assert lp.odom[3] == pytest.approx(0.0, abs=1e-6) and lp.odom[5] == pytest.approx(0.1, abs=1e-3)
    lp.c.request_mode("car")
    lp.run(10.0, vx=0.2)
    assert lp.c.active_mode == k.CAR and lp.odom[3] == pytest.approx(0.2, abs=1e-3)


def test_four_wheel_mode_and_no_motion_without_feedback():
    lp = Loop()
    lp.run(1.0)
    lp.run(1.0, feedback=False)                                   # feedback becomes stale
    lp.c.request_mode("four_wheel")
    lp.run(1.0, vx=0.2, feedback=False)
    assert lp.c.transition == STOPPING                            # cannot confirm the stop
    assert all(s == 0.0 for _a, s in lp.out.values())
    lp.run(10.0, vx=0.2, w=0.03)
    assert lp.c.active_mode == k.FOUR_WHEEL
    assert lp.out["fl"][0] == pytest.approx(-lp.out["bl"][0])     # counter-phase
    assert lp.c.request_mode("bogus")[0] is False


def test_transition_timeout_reported_and_robot_held():
    lp = Loop()
    lp.run(1.0)
    lp.c.request_mode("on_the_spot")
    lp.run(16.0, w=0.1, feedback=False)
    assert lp.c.transition_error and lp.c.transition in (STOPPING, ALIGNING)
    assert all(s == 0.0 for _a, s in lp.out.values())


def test_car_mode_yaw_limit_and_steering_range():
    lp = Loop()
    lp.run(5.0, vx=0.3, w=0.5)                                    # far too tight for car mode
    assert abs(lp.out["fl"][0]) <= 0.33 + 1e-6
    for wheel, (lo, hi) in lp.c.limits.items():
        assert lo <= lp.out[wheel][0] <= hi


def test_steering_rate_limit_and_gate():
    lp = Loop(max_steering_rate=0.1)
    lp.c.request_mode("four_wheel")
    lp.run(2.0)
    lp.run(0.5, vx=0.3, w=0.05)
    assert abs(lp.out["fl"][0]) <= 0.1 * 0.5 + 1e-6               # angle limited to 0.1 rad/s
    assert lp.out["fr"][1] < 0.3 / G.wheel_radius * 0.99          # speed gated while steering lags


def test_steering_at_speed_does_not_jerk():
    """Reviewer finding: a stick movement at speed used to drop all wheel speeds to 0 in one cycle."""
    lp = Loop()
    lp.run(4.0, vx=0.5)
    speeds = []
    for _ in range(60):
        lp.run(0.05, vx=0.5, w=0.2)
        speeds.append(lp.out["fl"][1] * G.wheel_radius)
    drops = [a - b for a, b in zip(speeds, speeds[1:])]
    assert max(drops) < 0.3 * 0.05 * 3 and min(speeds) > 0.4      # no sudden slow-down
    angle_steps = []
    prev = None
    for _ in range(20):
        lp.run(0.05, vx=0.5, w=-0.2)
        if prev is not None:
            angle_steps.append(abs(lp.out["fl"][0] - prev))
        prev = lp.out["fl"][0]
    assert max(angle_steps) <= 0.35 * 0.05 + 1e-6                 # steering rate respected


def test_start_in_a_curve_wheels_stay_consistent():
    """From standstill into a curve: the curve grows at the steering rate while the speed ramps up,
    and at every moment the four wheels match one rigid-body motion (no wheel fights another)."""
    lp = Loop()
    lp.c.request_mode("four_wheel")
    lp.run(1.0)
    prev = None
    for _ in range(80):
        lp.run(0.05, vx=0.3, w=0.05)
        out = {k: (a, s * G.wheel_radius) for k, (a, s) in lp.out.items()}
        if lp.c.out_vx > 0.01:
            assert k.odometry_fit(G, out) == pytest.approx(
                (lp.c.out_vx, 0.0, lp.c.out_w), abs=1e-6)
        if prev is not None:
            assert max(abs(out[k][0] - prev[k][0]) for k in out) <= 0.35 * 0.05 + 1e-6
        prev = out
    assert lp.c.out_vx == pytest.approx(0.3, abs=1e-6) and lp.c.out_k == pytest.approx(0.05 / 0.3, abs=1e-3)


def test_stop_in_a_curve_keeps_the_curve():
    """Reviewer finding: stopping in a curve used to swerve / take too long."""
    lp = Loop(max_linear_speed=0.5)
    lp.run(8.0, vx=0.5, w=0.06)
    k0, angle0 = lp.c.out_k, lp.out["fl"][0]
    t = 0.0
    while lp.c.out_vx > 0:
        lp.run(0.05)
        t += 0.05
        assert lp.c.out_k == pytest.approx(k0) and lp.out["fl"][0] == pytest.approx(angle0)   # no swerve
    assert t == pytest.approx(0.5 / 0.15, abs=0.1)                # same time as a straight stop


def test_reverse_with_the_same_stick_keeps_the_curve():
    lp = Loop()
    lp.run(8.0, vx=0.3, w=0.3 * 0.1)
    angle = lp.out["fl"][0]
    for _ in range(100):
        lp.run(0.05, vx=-0.15, w=-0.15 * 0.1)                     # teleop: w = vx * curve
        assert lp.out["fl"][0] == pytest.approx(angle, abs=1e-6)
    assert lp.c.out_vx == pytest.approx(-0.15) and lp.out["fl"][1] < 0


def test_motion_not_allowed_holds_zero_and_restarts_from_zero():
    lp = Loop()
    lp.run(4.0, vx=0.3)
    lp.c.set_motion_allowed(False)
    lp.run(0.05, vx=0.3)
    assert all(abs(s) < 1e-9 for _a, s in lp.out.values())
    lp.run(1.0, vx=0.3)
    lp.c.set_motion_allowed(True)
    lp.run(0.05, vx=0.3)
    assert lp.c.out_vx == pytest.approx(0.15 * 0.05)               # ramps up from 0 again


def test_wheel_speed_limit_keeps_wheels_consistent():
    lp = Loop(max_wheel_speed_rad_s=1.0)
    lp.c.request_mode("four_wheel")
    lp.run(1.0)
    lp.run(10.0, vx=0.5, w=0.09)
    speeds = {k: s for k, (_a, s) in lp.out.items()}
    assert max(abs(v) for v in speeds.values()) == pytest.approx(1.0, abs=1e-6)
    ratio = speeds["fr"] / speeds["fl"]
    full = k.wheels_from_body(G, *k.four_wheel_body(lp.c.out_vx, lp.c.out_w))
    assert ratio == pytest.approx(full["fr"].speed / full["fl"].speed, rel=1e-6)   # same proportions


def test_cancelled_mode_change_realigns_before_driving():
    """Reviewer finding: cancelling a mode change half-way drove with the wheels still mis-steered."""
    lp = Loop()
    lp.run(1.0)
    lp.c.request_mode("on_the_spot")
    lp.run(1.0)                                                   # stopped, now ALIGNING ...
    assert lp.c.transition == ALIGNING and abs(lp.out["fl"][0]) > 0.2
    lp.c.request_mode("car")                                      # ... cancelled
    lp.run(0.5, vx=0.2)
    assert all(abs(s) < 1e-9 for _a, s in lp.out.values())        # no driving while mis-steered
    lp.run(5.0, vx=0.2)
    assert abs(lp.out["fl"][0]) < 1e-6 and lp.out["fl"][1] > 0.4  # straight again, then driving


def test_fixed_turn_command_reversal_does_not_swerve_first():
    lp = Loop()
    lp.run(8.0, vx=0.3, w=0.03)
    angle = lp.out["fl"][0]
    while lp.c.out_vx > 0.01:
        lp.run(0.05, vx=-0.3, w=0.03)                             # Nav2-style: same w, vx reversed
        assert lp.out["fl"][0] == pytest.approx(angle, abs=1e-6)  # still rolling forward: same curve


def test_too_fast_command_keeps_its_curve():
    """Audit A1: vx above the limit used to be clamped first, so the curve k = w / vx got tighter."""
    lp = Loop()
    lp.c.request_mode("four_wheel")
    lp.run(1.0)
    lp.run(8.0, vx=1.0, w=0.1)                                     # asks for radius 10 m
    assert lp.c.out_vx == pytest.approx(0.5) and lp.c.out_k == pytest.approx(0.1, abs=1e-6)
    lp2 = Loop(max_linear_speed=0.3)
    lp2.run(6.0, vx=0.5, w=0.025)                                  # car, k = 0.05
    assert lp2.c.out_vx == pytest.approx(0.3) and lp2.c.out_k == pytest.approx(0.05, abs=1e-6)


@pytest.mark.parametrize("mode", ["car", "four_wheel"])
def test_ramp_and_gate_share_one_acceleration_budget(mode):
    """Audit A2: with slow steering (gate active) the robot's real speed still changes by at most
    max_linear_accel. Slow actuators: the measured angle follows at only 0.2 rad/s."""
    import random
    rnd = random.Random(7)
    c = VehicleController(VehicleParams())
    c.request_mode(mode)
    t, plant = 100.0, {w: 0.0 for w in ("fr", "fl", "bl", "br")}
    worst, prev_vx = 0.0, None
    for i in range(1200):
        t += 0.05
        if i % 40 == 0:
            vx, w = rnd.uniform(-0.6, 0.6), rnd.uniform(-0.2, 0.2)
        c.set_twist(vx, w, t)
        out = c.step(t)
        for wh, (a, s) in out.items():
            plant[wh] += max(-0.01, min(0.01, a - plant[wh]))         # 0.2 rad/s actuator
            c.set_wheel_feedback(wh, t, speed_rad_s=s, angle_rad=plant[wh])
        if c.transition != NONE:
            prev_vx = None
            continue
        fit = k.odometry_fit(G, {wh: (a, s * G.wheel_radius) for wh, (a, s) in out.items()})
        vx_real = fit[0] if fit else 0.0
        if prev_vx is not None:
            worst = max(worst, abs(vx_real - prev_vx))
        prev_vx = vx_real
    assert worst <= 0.15 * 0.05 * 1.02, worst
