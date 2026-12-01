"""Whole-system offline test: the real driver code + vehicle controller against the simulated
wheel bus (4 Sevcons, 4 steering LINAKs, 4 lift LINAKs) on python-can's VIRTUAL bus.
No CAN hardware, no robot.

Each scenario writes all bus traffic in candump -L format to $LINAK_TEST_LOG_DIR (if set).
"""

import os
import threading
import time

import can
import pytest

from linak_steering.driver import sevcon_drive as sd
from linak_steering.driver import sdo_client
from linak_steering.driver import wheel_driver as wd
from linak_steering.driver.can_bus import CanInterface
from linak_steering.driver.config import WHEELS, DriverConfig
from linak_steering.vehicle.controller import VehicleController
from wheel_bus_sim import WheelBusSimulator

TEST_PASSWORD = 4242            # test value only; the real value is only in config/wheel_system.yaml


@pytest.fixture(autouse=True)
def fast_timeouts(monkeypatch):
    """Shorter waits than on the robot, so failure cases do not take minutes."""
    monkeypatch.setattr(sdo_client, "SDO_TIMEOUT_S", 0.3)
    monkeypatch.setattr(sd, "STEP_TIMEOUT_S", 1.0)
    monkeypatch.setattr(sd, "PRECHARGE_TIMEOUT_S", 2.0)
    monkeypatch.setattr(sd, "HEARTBEAT_TIMEOUT_S", 1.5)


class Sniffer:
    """A separate bus instance that records every frame."""

    def __init__(self, channel, name):
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.frames, self.name, self._run = [], name, True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while self._run:
            msg = self.bus.recv(timeout=0.05)
            if msg is not None:
                self.frames.append((msg.timestamp or time.time(), msg.arbitration_id, bytes(msg.data)))

    def data(self, can_id):
        return [d for _t, i, d in self.frames if i == can_id]

    def close(self):
        self._run = False
        self.thread.join(1.0)
        self.bus.shutdown()
        log_dir = os.environ.get("LINAK_TEST_LOG_DIR")
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            with open(os.path.join(log_dir, f"{self.name}.log"), "w", encoding="ascii") as f:
                for t, i, d in self.frames:
                    f.write(f"({t:.6f}) vcan0 {i:03X}#{d.hex().upper()}\n")


class System:
    """Simulator + sniffer + driver on one virtual channel."""

    def __init__(self, name, main_power=True, lift=True, **cfg):
        self.channel = f"sim_{name}_{time.monotonic_ns()}"
        self.sim = WheelBusSimulator("virtual", self.channel, TEST_PASSWORD, lift=lift)
        self.sim.main_power = main_power
        self.sniffer = Sniffer(self.channel, name)
        self.cfg = DriverConfig(can_interface="virtual", can_channel=self.channel,
                                sevcon_password=TEST_PASSWORD, lift_enabled=lift, **cfg)
        self.logs, self.lock = [], threading.Lock()
        bus = can.Bus(interface="virtual", channel=self.channel)
        self.drv = wd.WheelDriver(self.cfg, self._log, can_if=CanInterface("virtual", self.channel, self._log, bus))

    def _log(self, level, text):
        with self.lock:
            self.logs.append((level, text))

    def errors(self):
        return [t for lvl, t in self.logs if lvl == "error"]

    def start(self):
        self.sim.start()
        self.drv.start()
        assert wait(lambda: self.drv.state == wd.READY and self.drv.idle(), 20), self.logs[-20:]

    def enable(self):
        assert self.drv.request_enable()[0]
        assert wait(lambda: self.drv.state == wd.ENABLED, 10), self.logs[-15:]

    def stop(self):
        self.drv.shutdown()
        self.sim.stop()
        self.sniffer.close()


def wait(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


@pytest.fixture
def system(request):
    s = System(request.node.name)
    yield s
    s.stop()


def drive(s, ctrl, seconds, vx=0.0, w=0.0):
    """Vehicle controller <-> driver, exactly like the two ROS nodes exchange their topics."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        now = time.monotonic()
        ctrl.set_twist(vx, w, now)
        snap = s.drv.snapshot()["wheels"]
        for wh in WHEELS:
            ctrl.set_wheel_feedback(wh, now, speed_rad_s=snap[wh]["speed_rad_s"], angle_rad=snap[wh]["angle_rad"])
        for wh, (angle, speed) in ctrl.step(now).items():
            s.drv.set_wheel_speed(wh, speed)
            s.drv.set_steering_angle(wh, angle)
        ctrl.update_odometry(now)
        time.sleep(0.05)


def writes(dev, index, sub):
    return [v for i, sb, v in dev.writes if (i, sb) == (index, sub)]


# ============================================================================ scenarios
def test_startup(system):
    system.start()
    drv, sim, sn = system.drv, system.sim, system.sniffer
    assert all(d.state == sd.READY for d in drv.drives.values())
    assert all(a.state == "READY" for a in drv.linaks())
    for dev in sim.sevcons.values():
        assert dev.access == 4 and dev.heartbeat_ms == 500 and dev.nmt == 0x05
        first_login = [k for k, (i, sb, _v) in enumerate(dev.writes) if (i, sb) == (0x5000, 2)][0]
        assert all(k > first_login for k, (i, sb, _v) in enumerate(dev.writes) if (i, sb) in dev.PROTECTED)
        assert not writes(dev, 0x6060, 0)                       # mode never written
        assert dev.brake_output == 0 and dev.state == 0x40      # nothing switched on at start
    nmt = sn.data(0x000)
    assert nmt and all(d[0] == 0x01 and d[1] != 0 for d in nmt)  # only per-node Start, never broadcast
    time.sleep(0.5)
    assert len(sn.data(0x745)) > 5 and all(len(d) == 8 for d in sn.data(0x080))
    assert sim.master_ids_seen == {69}                           # never 0x701 (V1 clash)


def test_enable_with_main_power_on(system):
    """The normal case (as with V1): main power already on, so no precharge is needed."""
    system.start()
    ctrl = VehicleController()
    drive(system, ctrl, 1.0)                                     # steering targets before enable ...
    assert all(lk.target is None for n, lk in system.sim.linaks.items() if n <= 8)   # ... are not sent
    system.enable()
    for dev in system.sim.sevcons.values():
        assert not writes(dev, 0x5180, 0)                        # already charged: no precharge
        seq = dev.writes
        i_brake = seq.index((0x6C11, 2, 0x1800))
        i_enable = max(k for k, w in enumerate(seq) if w == (0x6040, 0, 0x0F))
        assert i_brake < i_enable and dev.brake_output == 0x1800 and dev.state == 0x27


def test_enable_without_main_power_reports_it():
    s = System("no_main_power", main_power=False, lift=False)
    try:
        s.start()
        s.drv.request_enable()
        assert wait(lambda: s.drv.idle() and s.drv.state == wd.READY, 20)
        assert "no main power" in s.drv.last_error
        for dev in s.sim.sevcons.values():
            assert writes(dev, 0x5180, 0) == [1]                 # precharge was done
            assert dev.brake_output == 0 and dev.state == 0x40   # everything switched off again
    finally:
        s.stop()


def test_driving_in_all_modes(system):
    system.start()
    system.enable()
    ctrl = VehicleController()
    r = ctrl.p.geometry.wheel_radius
    drive(system, ctrl, 3.0, vx=0.2)
    sim = system.sim
    expected = 0.2 / r * 144 / 0.104719755
    assert sim.sevcons[2].velocity == pytest.approx(expected, rel=0.02)
    assert sim.sevcons[1].velocity == pytest.approx(-expected, rel=0.02)    # fr turns the other way
    drive(system, ctrl, 4.0, vx=0.2, w=0.02)                     # car mode curve to the left
    snap = system.drv.snapshot()["wheels"]
    assert abs(snap["bl"]["angle_rad"]) < 0.01 and snap["fl"]["angle_rad"] > 0.05
    assert snap["bl"]["speed_rad_s"] < snap["br"]["speed_rad_s"]
    ctrl.request_mode("on_the_spot")
    drive(system, ctrl, 14.0, w=0.05)
    assert ctrl.active_mode == "on_the_spot"
    snap = system.drv.snapshot()["wheels"]
    assert abs(snap["fl"]["angle_rad"]) == pytest.approx(0.911, abs=0.05)
    assert snap["fl"]["speed_rad_s"] < 0 < snap["fr"]["speed_rad_s"]
    ctrl.request_mode("four_wheel")
    drive(system, ctrl, 14.0, vx=0.2, w=0.03)
    assert ctrl.active_mode == "four_wheel"
    snap = system.drv.snapshot()["wheels"]
    assert snap["fl"]["angle_rad"] == pytest.approx(-snap["bl"]["angle_rad"], abs=0.02)
    assert not system.errors(), system.errors()


def test_drive_fault_stops_everything_and_recovers(system):
    system.start()
    system.enable()
    drv = system.drv
    for w in WHEELS:
        drv.set_wheel_speed(w, 0.3)
    time.sleep(0.5)
    system.sim.sevcons[2].inject_fault(0x5103)                   # status 0x28 + EMCY (V1 missed 0x28)
    assert wait(lambda: drv.fault_stop, 3)
    assert drv.drives["fl"].state == sd.FAULT
    assert all(drv.drives[w].state == sd.ENABLED for w in ("fr", "bl", "br"))
    time.sleep(0.3)
    assert all(d.target_rpm == 0 for d in drv.drives.values())   # every wheel to 0
    assert any("EMCY" in t and "0x5103" in t for t in system.errors())
    assert wait(lambda: drv.drives["fl"].active_faults, 3) and "0x5103" in drv.drives["fl"].active_faults[0]
    assert drv.request_enable()[0] is False                      # reset first
    drv.request_reset_faults()
    assert wait(lambda: drv.idle() and not drv.fault_stop, 20), system.logs[-10:]
    w2 = system.sim.sevcons[2].writes                             # audit C-M4: brake written after the reset
    reset_at = max(k for k, w in enumerate(w2) if w == (0x6040, 0, 0x80))
    assert (0x6C11, 2, 0) in w2[reset_at:]
    system.enable()
    assert all(d.state == 0x27 for d in system.sim.sevcons.values())


def test_drive_reboot_relogin_and_brake_written_again(system):
    """The brake bug of 2026-10-09: after a drive restart V1 never wrote the brake output again."""
    system.start()
    system.enable()
    sim4, drv = system.sim.sevcons[4], system.drv
    sim4.reboot()                                                # logic power dip on node 4
    assert sim4.access == 0 and sim4.brake_output == 0
    assert wait(lambda: drv.fault_stop, 3)
    assert wait(lambda: drv.drives["br"].state == sd.READY and sim4.access == 4, 10), system.logs[-10:]
    drv.request_reset_faults()
    assert wait(lambda: drv.idle() and drv.state == wd.READY, 20)
    system.enable()
    assert sim4.brake_output == 0x1800 and sim4.state == 0x27


def test_stop_during_enable_is_not_undone():
    """STOP while enable is still running cancels the enable (reviewer finding)."""
    s = System("stop_during_enable", main_power=False, lift=False)
    try:
        s.start()
        s.drv.request_enable()
        assert wait(lambda: s.drv.state == wd.ENABLING, 5)
        time.sleep(0.2)
        s.drv.request_stop_all()
        assert wait(lambda: s.drv.idle(), 15)
        assert s.drv.state == wd.READY and s.drv.stop_latched and not s.drv.motion_allowed()
        assert all(dev.brake_output == 0 for dev in s.sim.sevcons.values())
    finally:
        s.stop()


def test_fault_stop_applies_the_brakes(system):
    system.start()
    system.enable()
    system.sim.sevcons[3].inject_fault(0x5103)
    assert wait(lambda: system.drv.fault_stop, 3)
    assert wait(lambda: system.drv.idle() and system.drv.state == wd.READY, 10)
    assert all(dev.brake_output == 0 for dev in system.sim.sevcons.values())     # brakes on everywhere
    assert all(dev.state in (0x40, 0x08) for dev in system.sim.sevcons.values())  # drives off
    assert system.drv.request_enable()[0] is False                             # reset first
    assert not any("NOT CONFIRMED OFF" in t for t in system.errors())           # in fault = power stage off


def test_linak_fault_survives_a_communication_loss(system):
    system.start()
    lift = system.drv.lift[0]
    system.sim.linaks[9].error = 2                               # hall sensor error
    assert wait(lambda: lift.state == "FAULT", 3)
    lift.supervise(time.monotonic() + 5.0)                       # as if no status PDO for 5 s
    assert lift.state == "COMM_LOST"
    time.sleep(0.6)                                              # next status PDO arrives
    assert lift.state == "FAULT"


def test_drive_back_after_can_dropout_is_switched_off(system):
    """Reviewer finding: a drive cut off from the bus while driving came back still on, brake released."""
    system.start()
    system.enable()
    drv, sim2 = system.drv, system.sim.sevcons[2]
    sim2.muted = True
    assert wait(lambda: drv.fault_stop, 4)
    assert wait(lambda: drv.idle() and drv.state == wd.READY, 20)
    sim2.muted = False                                           # the drive hears and answers again
    assert wait(lambda: sim2.brake_output == 0 and sim2.state in (0x40, 0x08), 10), (sim2.brake_output, sim2.state)
    assert all(d.brake_output == 0 and d.state == 0x40 for n, d in system.sim.sevcons.items() if n != 2)
    drv.request_reset_faults()
    assert wait(lambda: drv.idle() and not drv.fault_stop, 20)
    system.enable()                                              # and it can be used again


def test_optional_watchdog_and_old_fault_cleared_at_start():
    s = System("watchdog", lift=False, sevcon_watchdog_ms=500)
    try:
        s.sim.sevcons[3].faults = [0x530B]                       # heartbeat fault left from last time
        s.sim.sevcons[3].state = 0x08
        s.start()
        for dev in s.sim.sevcons.values():
            assert (0x1016, 1, (69 << 16) | 500) in dev.writes   # watchdog on PC heartbeat 0x745
        assert s.drv.drives["bl"].state == sd.READY              # old fault cleared once at start
        s.enable()
    finally:
        s.stop()


def test_command_timeout_and_stop_all(system):
    system.start()
    system.enable()
    drv, sim = system.drv, system.sim
    for w in WHEELS:
        drv.set_wheel_speed(w, 0.3)
    time.sleep(0.3)
    assert sim.sevcons[2].target_rpm > 0
    time.sleep(1.0)                                              # no new command for > 0.5 s
    assert sim.sevcons[2].target_rpm == 0
    drv.request_stop_all()
    for _ in range(10):
        for w in WHEELS:
            drv.set_wheel_speed(w, 0.3)
        time.sleep(0.05)
    assert sim.sevcons[2].target_rpm == 0                        # latched until enable
    assert drv.request_enable()[0]
    for _ in range(10):
        for w in WHEELS:
            drv.set_wheel_speed(w, 0.3)
        time.sleep(0.05)
    assert sim.sevcons[2].target_rpm > 0


def test_steering_moves_together_and_rejects_impossible_angles(system):
    system.start()
    system.enable()
    drv = system.drv
    drv.set_steering_angle("fr", 1.5)                            # far outside the stroke
    assert any("rejected" in t for t in system.errors())
    for _ in range(5):
        drv.set_steering_angle("fr", 0.1)                        # only one of four: not applied
        time.sleep(0.05)
    assert system.sim.linaks[5].target is None
    for _ in range(40):
        for w in WHEELS:
            drv.set_steering_angle(w, 0.1)
        time.sleep(0.05)
    for w in WHEELS:
        assert drv.steering[w].angle_rad() == pytest.approx(0.1, abs=0.01), w


def test_lift_only_when_enabled_and_in_range(system):
    system.start()
    drv, lift = system.drv, system.sim.linaks[9]
    for _ in range(10):
        drv.set_lift_mm(250.0)
        time.sleep(0.05)
    assert lift.target is None                                   # not enabled: nothing moves
    system.enable()
    drv.set_lift_mm(50.0)                                        # below the 120 mm minimum
    assert any("lift target" in t for t in system.errors())
    for _ in range(60):
        drv.set_lift_mm(205.0)
        time.sleep(0.05)
    assert all(a.position_mm == pytest.approx(205.0, abs=1.0) for a in drv.lift)


def test_steering_heartbeat_loss_stops_everything(system):
    system.start()
    system.enable()
    system.drv.heartbeat_on = False                              # PC heartbeat 0x745 stops (as if the driver hung)
    assert wait(lambda: system.sim.linaks[5].error == 8, 3)
    assert wait(lambda: system.drv.fault_stop, 3)
    assert wait(lambda: all(a.state == "FAULT" for a in system.drv.steering.values()), 3)


def test_disable_and_enable_again(system):
    system.start()
    system.enable()
    system.drv.request_disable()
    assert wait(lambda: system.drv.idle() and system.drv.state == wd.READY, 10)
    assert all(d.state == sd.READY for d in system.drv.drives.values())
    assert all(s.brake_output == 0 and s.state == 0x40 for s in system.sim.sevcons.values())
    system.enable()                                              # no reset needed after a disable
    assert not system.errors(), system.errors()


def test_shutdown_order(system):
    system.start()
    system.enable()
    sim = system.sim
    system.drv.shutdown()
    for dev in sim.sevcons.values():
        last_brake_off = max(k for k, w in enumerate(dev.writes) if w == (0x6C11, 2, 0))
        last_disable = max(k for k, w in enumerate(dev.writes) if w == (0x6040, 0, 0x0D))
        assert last_brake_off < last_disable and dev.state == 0x40
    n = sim.sync_count
    time.sleep(0.3)
    assert sim.sync_count == n                                   # SYNC stopped
    assert not system.errors(), system.errors()


def test_drive_that_does_not_answer_is_not_reported_as_off(system):
    """2026-10-12 (can0 removed while driving): the log said 'drives off, brakes on' although no
    write had reached any drive."""
    system.start()
    system.enable()
    system.sim.sevcons[2].muted = True
    system.drv.shutdown()
    errors = " ".join(system.errors())
    assert "NOT CONFIRMED OFF: sevcon_fl" in errors and "sevcon_fr" not in errors.split("NOT CONFIRMED OFF")[1]
    assert any("NOT confirmed off" in t for _l, t in system.logs)


def test_wrong_mode_is_reported():
    s = System("wrong_mode", lift=False)
    try:
        s.sim.sevcons[2].od[(0x6061, 0)] = (4, 1, "r")
        s.start()
        assert s.drv.drives["fl"].state == sd.ERROR and "mode 0x6061 = 4" in s.drv.drives["fl"].last_error
        s.drv.request_enable()
        assert wait(lambda: s.drv.idle() and s.drv.state == wd.READY, 15)
        assert "not ready" in s.drv.last_error
    finally:
        s.stop()


def test_single_wheel_leaves_the_others_alone():
    s = System("single_wheel", lift=False, wheels=("fr",), steering=())
    try:
        s.start()
        s.enable()
        assert s.sim.sevcons[1].state == 0x27
        for n in (2, 3, 4):
            assert not s.sim.sevcons[n].writes and s.sim.sevcons[n].nmt != 0x05   # never touched
    finally:
        s.stop()


def test_unverified_command_pdo_falls_back_to_sdo():
    """Drive 3 stores a different command PDO layout: no PDO to it, speed by SDO (V1 method)."""
    s = System("sdo_fallback", lift=False)
    try:
        s.sim.sevcons[3].od[(0x1600, 2)] = (0x60710010, 4, "rw")    # target torque instead of speed
        s.start()
        drv = s.drv
        assert drv.drives["bl"].speed_method == "sdo"
        assert all(drv.drives[w].speed_method == "pdo" for w in ("fr", "fl", "br"))
        s.enable()
        for _ in range(20):
            for w in WHEELS:
                drv.set_wheel_speed(w, 0.3)
            time.sleep(0.05)
        expected = round(0.3 * 144 / 0.104719755)
        assert s.sim.sevcons[3].target_rpm == expected and s.sim.sevcons[3].sdo_speed_writes > 0
        assert s.sim.sevcons[2].target_rpm == expected
        assert not s.sniffer.data(0x203)                             # never a command PDO to node 3
    finally:
        s.stop()


# ============================================================================ audit 4 (2026-10-11)
@pytest.mark.parametrize("method", ["pdo", "sdo"])
def test_drive_left_on_by_a_crashed_run_is_made_safe_at_start(method):
    """The last run was killed while driving: drives still on, brakes released, old speed.
    Start-up must stop the wheel, apply the brake and switch the drive off (audit H1)."""
    s = System(f"crashed_{method}", lift=False, speed_method=method)
    try:
        for dev in s.sim.sevcons.values():
            dev.access, dev.nmt, dev.heartbeat_ms, dev.cap = 4, 0x05, 500, 48 * 16
            dev.state, dev.controlword, dev.brake_output = 0x27, 0x0F, 0x1800
            dev.target_rpm = dev.velocity = 300
        s.start()
        for dev in s.sim.sevcons.values():
            assert dev.brake_output == 0 and dev.state == 0x40 and dev.target_rpm == 0
            order = [(i, sb, v) for i, sb, v in dev.writes if (i, sb) in ((0x60FF, 0), (0x6C11, 2), (0x6040, 0))]
            assert order[:3] == [(0x60FF, 0, 0), (0x6C11, 2, 0), (0x6040, 0, 0x0D)], order
        assert any("found switched on" in t for _l, t in s.logs)
    finally:
        s.stop()


def test_crashed_run_all_wheels_get_speed_0_at_once():
    """2026-10-12 (kill -9 on the real ROS 2 stack): make-safe ran drive by drive and waited for each
    wheel to stop, so the last wheel kept its old speed for several seconds while the first one stopped."""
    s = System("crashed_parallel", lift=False)
    try:
        for dev in s.sim.sevcons.values():
            dev.access, dev.nmt, dev.heartbeat_ms, dev.cap = 4, 0x05, 500, 48 * 16
            dev.state, dev.controlword, dev.brake_output = 0x27, 0x0F, 0x1800
            dev.target_rpm = dev.velocity = 2400                        # 0.8 s to stop at the sim's 3000 rpm/s
        s.start()
        zero = bytes.fromhex("23FF600000000000")
        first = [min(t for t, i, d in s.sniffer.frames if i == 0x600 + n and d == zero) for n in (1, 2, 3, 4)]
        assert max(first) - min(first) < 0.3, first
        assert all(dev.brake_output == 0 and dev.state == 0x40 for dev in s.sim.sevcons.values())
    finally:
        s.stop()


def test_heartbeat_consumer_stored_in_a_drive_is_decoded():
    """Found 2026-10-12: a drive whose stored 0x1016 watches V1's node 1 (0x701) or another missing
    heartbeat can fault with 0x530B under this driver (0x745): say so at start, with the fix."""
    s = System("hb_consumer", lift=False)
    try:
        s.sim.sevcons[4].od[(0x1016, 1)] = ((1 << 16) | 500, 4, "rw")       # node 1, 500 ms: too tight
        s.sim.sevcons[3].od[(0x1016, 1)] = ((69 << 16) | 500, 4, "rw")      # the PC heartbeat: fine
        s.sim.sevcons[2].od[(0x1016, 1)] = ((1 << 16) | 3000, 4, "rw")      # Sevcon 1's own heartbeat, 3 s
        s.start()
        logs = [(lvl, t) for lvl, t in s.logs if "heartbeat check" in t]
        assert any(lvl == "error" and "node 4]" in t and "0x530B" in t and "sevcon_watchdog_ms" in t
                   for lvl, t in logs), logs
        assert any(lvl == "info" and "node 3]" in t and "OK" in t for lvl, t in logs), logs
        assert any(lvl == "warning" and "node 2]" in t for lvl, t in logs), logs
        assert not any("node 1]" in t for _l, t in logs)                     # nothing stored: silent
    finally:
        s.stop()


def test_brake_output_always_written_at_start(system):
    """Even a drive that is off gets 0x6C11/2 = 0 at start: its brake output is never trusted."""
    system.sim.sevcons[1].brake_output = 0x1800        # left released, power stage already off
    system.start()
    assert system.sim.sevcons[1].brake_output == 0
    assert all(writes(dev, 0x6C11, 2)[:1] == [0] for dev in system.sim.sevcons.values())


def test_drive_leaving_nmt_operational_stops_everything(system):
    """A drive put into pre-operational ignores command PDOs and would keep its speed (audit M3)."""
    system.start()
    system.enable()
    drv, sim2 = system.drv, system.sim.sevcons[2]
    for _ in range(30):
        for w in WHEELS:
            drv.set_wheel_speed(w, 0.5)
        time.sleep(0.05)
    sim2.nmt = 0x7F                                   # pre-operational, still Operation enabled
    assert wait(lambda: drv.fault_stop, 3)
    assert drv.drives["fl"].state == sd.FAULT
    assert wait(lambda: drv.idle() and drv.state == wd.READY, 15)
    assert abs(sim2.velocity) < 1 and sim2.brake_output == 0 and sim2.state == 0x40
    drv.request_reset_faults()                        # restarts the drive (NMT Start again)
    assert wait(lambda: drv.idle() and not drv.fault_stop, 20)
    assert sim2.nmt == 0x05 and drv.drives["fl"].state == sd.READY
    system.enable()


def test_watchdog_that_does_not_take_is_not_ignored():
    """Driver restarted while the drives are operational: a Gen4 may refuse the 0x1016 write.
    Already set (from the last run) is fine; refused and not set stops that drive (audit M4)."""
    s = System("watchdog_refused", lift=False, sevcon_watchdog_ms=500)
    try:
        wanted = (69 << 16) | 500
        s.sim.start()
        time.sleep(0.2)
        for n in (2, 3):
            dev = s.sim.sevcons[n]
            dev.nmt = 0x05                                       # still operational from the last run
            dev.refuse_when_operational = {(0x1016, 1)}
        s.sim.sevcons[3].od[(0x1016, 1)] = (wanted, 4, "rw")    # still set from the last run
        s.drv.start()
        assert wait(lambda: s.drv.state == wd.READY and s.drv.idle(), 20)
        assert s.drv.drives["fl"].state == sd.ERROR and "watchdog" in s.drv.drives["fl"].last_error
        assert s.drv.drives["bl"].state == sd.READY and s.drv.drives["bl"].watchdog_ok
        assert s.drv.drives["fr"].watchdog_ok and s.drv.drives["br"].watchdog_ok
        s.drv.request_enable()
        assert wait(lambda: s.drv.idle(), 20)
        assert s.drv.state == wd.READY and "not ready" in s.drv.last_error
    finally:
        s.stop()


def test_disable_cancels_a_running_enable():
    s = System("disable_during_enable", main_power=False, lift=False)
    try:
        s.start()
        s.drv.request_enable()
        assert wait(lambda: s.drv.state == wd.ENABLING, 5)
        time.sleep(0.2)
        s.drv.request_disable()
        seen_enabled = []
        end = time.monotonic() + 15
        while time.monotonic() < end and not s.drv.idle():
            seen_enabled.append(s.drv.state == wd.ENABLED)
            time.sleep(0.02)
        assert s.drv.idle() and s.drv.state == wd.READY and not any(seen_enabled)
        assert all(dev.brake_output == 0 for dev in s.sim.sevcons.values())
        assert not s.drv._disable_pending                 # never sticks: the next enable works
        s.sim.main_power = True
        s.enable()
    finally:
        s.stop()


def test_stale_feedback_is_not_published(system):
    """A silent drive must not report its last speed forever (odometry would drift; audit A3)."""
    system.start()
    system.enable()
    drv = system.drv
    for _ in range(30):
        for w in WHEELS:
            drv.set_wheel_speed(w, 0.5)
        time.sleep(0.05)
    assert drv.snapshot()["wheels"]["fl"]["speed_rad_s"] is not None
    system.sim.sevcons[2].muted = True
    system.sim.linaks[6].muted = True
    time.sleep(1.0)
    snap = drv.snapshot()["wheels"]
    assert snap["fl"]["speed_rad_s"] is None and snap["fl"]["angle_rad"] is None
    assert snap["fr"]["speed_rad_s"] is not None


def test_lift_target_from_before_enable_is_not_applied(system):
    system.start()
    system.drv.set_lift_mm(300.0)                       # sent while the drives were off
    system.enable()
    time.sleep(0.3)
    assert all(a.target_code is None for a in system.drv.lift)
    system.drv.set_lift_mm(300.0)                       # a new target after enable is applied
    time.sleep(0.2)
    assert all(a.target_code is not None for a in system.drv.lift)


def test_enable_is_refused_while_a_disable_runs(system):
    """Audit C-M2/L10: Share/STOP -> Options -> Share while the disable ran left the robot ENABLED."""
    system.start()
    system.enable()
    drv = system.drv
    for w in WHEELS:
        drv.set_wheel_speed(w, 1.0)
    time.sleep(0.4)
    drv.request_disable()
    assert wait(lambda: drv.busy_job == "disable", 3)
    assert drv.request_enable()[0] is False
    drv.request_disable()
    assert wait(lambda: drv.idle(), 20)
    assert drv.state == wd.READY and all(d.state == 0x40 for d in system.sim.sevcons.values())


def test_drive_that_stays_on_after_0x000d_is_reported(system):
    """Audit C-M5: 0x000D accepted but the drive stays in Operation enabled -> not reported as off."""
    system.start()
    system.enable()
    dev = system.sim.sevcons[3]
    dev.apply_controlword = lambda cw: setattr(dev, "controlword", cw)     # ignores every control word now
    system.drv.shutdown()
    assert any("NOT CONFIRMED OFF: sevcon_bl" in t for t in system.errors()), system.errors()


def test_status_pdo_with_another_layout_is_not_used():
    """Audit C-L13: the status / speed PDO layout is read (read only); a different one is ignored."""
    s = System("tpdo_layout", lift=False)
    try:
        s.sim.sevcons[2].od[(0x1A01, 3)] = (0x60410010, 4, "rw")        # status word at byte 4, not 6
        s.sim.sevcons[2].od[(0x1A01, 4)] = (0x60790010, 4, "rw")
        s.start()
        fl = s.drv.drives["fl"]
        assert fl.feedback_pdos == {"status": False, "speed": True}
        assert all(d.feedback_pdos == {"status": True, "speed": True} for w, d in s.drv.drives.items() if w != "fl")
        assert any("status PDO 0x282" in t for _l, t in s.logs)
        s.enable()                                                       # status by SDO: still works
    finally:
        s.stop()
