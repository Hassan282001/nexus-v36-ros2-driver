"""The wheel-system driver: 4 Sevcon wheel drives, 4 LINAK steering actuators and the
4 LINAK frame-height (lift) actuators on one CAN bus. Pure Python, no ROS;
``driver_node.py`` is the thin ROS 2 wrapper.

Overall states (``WheelDriver.state``):
  STARTING   bus opened, devices being started (login, heartbeats, NMT Start)
  READY      communication up; drives off, brakes on; nothing moves
  ENABLING   capacitor check / brake release / drive switch-on running
  ENABLED    drives follow the wheel speeds; steering and lift follow their targets
  DISABLING  wheels to 0, brakes on, drives off
  OFF        shut down
A running enable stops at its next step when STOP, disable or shutdown is requested.
Two flags stop ALL motion while staying ENABLED:
  stop_latched  ~/stop_all was called; cleared by ~/enable
  fault_stop    a drive faulted, lost its heartbeat or rebooted while enabled;
                cleared by ~/reset_faults (then ~/enable)

Threads (nothing in the ROS executor ever waits for the bus):
  can_rx     receives every frame and updates the device objects
  sequencer  runs one job at a time: start-up, enable, disable, reset faults, restart
             of a rebooted device. Jobs may wait for SDO replies.
  control    20 Hz: PC heartbeat 0x745, command PDOs for drives, steering and lift,
             supervision. If this loop stops (crash or hang), the heartbeat stops too.
  sdo_<w>    one per drive, 20 Hz: SDO speed writes (drives without a verified PDO) and
             status reads when status PDOs are missing. One per drive, so a drive that
             stops answering cannot delay the others.
  SYNC (0x080, 20 Hz) is a periodic frame timed by the kernel (python-can send_periodic).

Power is NOT switched by this driver (as in V1): logic power, main power and actuator power
are switched outside it (PLC, key switch or jumpers). The driver only talks CAN.
"""

import math
import queue
import threading
import time
from concurrent.futures import ThreadPoolExecutor

from . import canopen as co
from . import linak_actuator as la
from . import sevcon_drive as sd
from .can_bus import CanInterface
from .config import (GEAR_RATIO, LIFT_NODE_IDS, LIFT_STROKE_MM, LINAK_MASTER_NODE_ID, SEVCON_DIRECTION,
                     SEVCON_NODE_ID, STEERING_NODE_ID, STEERING_POLARITY, STEERING_STROKE_MM, WHEELS)
from .conversions import mm_to_linak_code, steering_rad_to_mm, synchronised_speeds

STARTING, READY, ENABLING, ENABLED, DISABLING, OFF = (
    "STARTING", "READY", "ENABLING", "ENABLED", "DISABLING", "OFF")

CONTROL_PERIOD_S = 0.05          # 20 Hz (old loop_rate)
SYNC_PERIOD_S = 0.05             # 20 Hz, 8 zero bytes, as the old sync_driver.cpp:42-57
# The PC heartbeat 0x745 (data 05) is sent by the 20 Hz control loop itself (V1 sent it at 20 Hz too).
# So if this driver crashes OR hangs, the heartbeat stops: the LINAKs stop after 500 ms, and so do the
# Sevcons when sevcon_watchdog_ms is set.
WHEEL_COMMAND_TIMEOUT_S = 0.5    # no new wheel speed this long -> 0
STEERING_COMMAND_TIMEOUT_S = 1.0  # older targets do not count: the actuators keep their last target (old 1 s)
STOPPED_RAD_S = 0.02             # wheel counts as stopped (old sevcon_driver.cpp:214)
STOP_WAIT_S = 5.0                # max wait for the wheels to stop before switching off (0.5 m/s needs ~3.5 s)
FEEDBACK_MAX_AGE_S = 0.75        # older wheel speed / position feedback is not published
LINAK_MAX_SPEED, LINAK_MIN_SPEED = 200, 20   # speed byte range for steering moves


class WheelDriver:
    """Owns the bus, the devices and all sequences."""

    def __init__(self, cfg, log, can_if=None):
        """cfg: config.DriverConfig (validated). log: callable(level, text).
        can_if: an existing CanInterface (offline tests); normally opened here."""
        self.cfg = cfg.validate()
        self._log = log
        self.can_if = can_if or CanInterface(cfg.can_interface, cfg.can_channel, log)
        self.state = OFF
        self.last_error = ""
        self.stop_latched = False
        self.fault_stop = False
        self.fault_reason = ""
        self.busy_job = ""
        self._jobs = queue.PriorityQueue()     # (priority, order, name, func): urgent jobs first
        self._job_order = 0
        self._queued = set()
        self._lock = threading.Lock()
        self._running = False
        self._shutting_down = False
        self._threads = []
        self._wheel_cmd_time = {}
        self._steer_mm = {}                       # wheel -> (mm, time) from the latest commands
        self._lift_code = None
        self._motion_was_allowed = False
        self._throttle = {}
        self._other_sync_frames = 0
        self._other_745_frames = 0
        self.heartbeat_on = False               # control loop sends 0x745 once the start-up check is done
        self._secure_time = {}
        self._disable_pending = False            # ~/disable pressed: a running enable stops
        self.drives = {w: sd.SevconDrive(w, SEVCON_NODE_ID[w], SEVCON_DIRECTION[w], GEAR_RATIO,
                                         cfg, self.can_if, log) for w in cfg.wheels}
        for d in self.drives.values():           # a running enable stops at once on STOP / disable / shutdown
            d.cancel_requested = self._enable_cancelled
        self.steering = {w: la.LinakActuator(f"steering_{w}", STEERING_NODE_ID[w], self.can_if, log,
                                             STEERING_POLARITY[w], cfg.steering_offsets_rad[w])
                         for w in cfg.steering}
        self.lift = [la.LinakActuator(f"lift_{w}", n, self.can_if, log)
                     for w, n in zip(WHEELS, LIFT_NODE_IDS)] if cfg.lift_enabled else []
        # start-up check: nobody else may already send SYNC or our heartbeat ID 0x745
        self.can_if.add_handler(co.SYNC_COB_ID, lambda _m: self._count_foreign("sync"))
        self.can_if.add_handler(co.heartbeat_cob_id(LINAK_MASTER_NODE_ID), lambda _m: self._count_foreign("745"))

    # ======================================================================== helpers
    def _set_state(self, state, reason=""):
        if state != self.state:
            self._log("info", f"[driver] {self.state} -> {state}" + (f": {reason}" if reason else ""))
            self.state = state

    def _log_throttled(self, key, level, text, period=2.0):
        now = time.monotonic()
        if now - self._throttle.get(key, 0.0) >= period:
            self._throttle[key] = now
            self._log(level, "[driver] " + text)

    def _count_foreign(self, which):
        # Our own periodic frames may be looped back to us, so only count before we send them.
        if which == "sync" and not self.can_if.periodic_running("SYNC"):
            self._other_sync_frames += 1
        if which == "745" and not self.heartbeat_on:
            self._other_745_frames += 1

    def linaks(self):
        return list(self.steering.values()) + self.lift

    def idle(self):
        """True when no job runs or waits (used by the offline tests)."""
        with self._lock:
            return not self.busy_job and not self._queued

    # ======================================================================== threads and jobs
    def start(self):
        """Open the bus, start the threads, queue the start-up job. Returns at once."""
        self._running = True
        self.can_if.start()
        self._set_state(STARTING)
        loops = [("sequencer", self._sequencer_loop), ("control", self._control_loop)]
        loops += [(f"sdo_{w}", lambda d=d: self._sdo_loop(d)) for w, d in self.drives.items()]
        for name, target in loops:
            thread = threading.Thread(target=target, name=name, daemon=True)
            thread.start()
            self._threads.append(thread)
        self._queue_job("start-up", self._job_startup)

    def _queue_job(self, name, func, urgent=False, again_if_running=False):
        """Queue a job once (a job already queued or running under that name is not added again,
        except a running one with again_if_running). Urgent jobs (switching off after a fault) run
        before all others that are waiting."""
        with self._lock:
            if name in self._queued or (name == self.busy_job and not again_if_running):
                return False
            self._queued.add(name)
            self._job_order += 1
            self._jobs.put((0 if urgent else 1, self._job_order, name, func))
        return True

    def _sequencer_loop(self):
        while self._running:
            try:
                _prio, _order, name, func = self._jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            with self._lock:
                self._queued.discard(name)
                self.busy_job = name
            try:
                func()
            except Exception as exc:  # noqa: BLE001 - a failed job must never kill the driver
                self.last_error = f"{name} failed: {exc}"
                self._log("error", f"[driver] {self.last_error}")
            finally:
                with self._lock:
                    self.busy_job = ""

    def _start_device(self, device):
        """Start one device; errors are logged, never raised."""
        if isinstance(device, sd.SevconDrive):
            try:
                device.start()
            except sd.DriveStepError as exc:
                self._log("error", f"[driver] {exc}")
        else:
            device.start()

    def _prepare_drive(self, drive):
        """Login + make safe of one drive; errors are logged, never raised. True if it worked."""
        try:
            drive.prepare()
            return True
        except sd.DriveStepError as exc:
            self._log("error", f"[driver] {exc}")
            return False

    def _job_startup(self):
        time.sleep(0.3)                        # listen first: is someone else sending SYNC / 0x745?
        if self._other_sync_frames:
            self._log("error", "[driver] another device already sends SYNC (0x080): two SYNC senders "
                               "disturb the drives. Find it (a drive with 0x1005 bit 30, or another program).")
        if self._other_745_frames:
            self._log("error", "[driver] another device already sends 0x745 (the LINAK heartbeat): "
                               "is another driver (old ROS 1 stack, V1) still running?")
        self.can_if.start_periodic("SYNC", co.SYNC_COB_ID, bytes(8), SYNC_PERIOD_S)
        self.heartbeat_on = bool(self.linaks()) or self.cfg.sevcon_watchdog_ms > 0
        # A run that crashed while driving leaves drives on at their last speed: log in and make every
        # drive safe AT ONCE (speed 0, wait until stopped, brake on, 0x000D), so no wheel keeps turning
        # while another one is being stopped. The other start steps then go drive by drive (1 -> 4).
        drives = list(self.drives.values())
        with ThreadPoolExecutor(max_workers=max(1, len(drives))) as pool:
            prepared = list(pool.map(self._prepare_drive, drives))
        for d, ok in zip(drives, prepared):
            if self._shutting_down:
                return                          # Ctrl-C during start-up: the drives are already made safe
            if ok:
                try:
                    d.finish_start()
                except sd.DriveStepError as exc:
                    self._log("error", f"[driver] {exc}")
        for a in self.linaks():
            a.start()
        bad = [d.name for d in self.drives.values() if d.state != sd.READY]
        bad += [a.name for a in self.linaks() if a.state != la.READY]
        self.last_error = f"not ready after start-up: {', '.join(bad)}" if bad else ""
        self._set_state(READY, ("NOT ready: " + ", ".join(bad)) if bad
                        else "all devices ready - press Options (or call ~/enable) to drive")

    def _job_enable(self):
        """Capacitor check -> brakes released -> drives switched on (sevcon_drive.py steps 7-9)."""
        self._set_state(ENABLING)
        self._lift_code = None                 # targets sent before this enable are not applied
        self._steer_mm.clear()
        for d in self.drives.values():
            d.target_rad_s = 0.0
            if d.state in (sd.OFFLINE, sd.ERROR, sd.RESET, sd.COMM_LOST):
                self._start_device(d)
        for a in self.steering.values():
            # restart what lost communication; a FAULT (also one hidden by a later CAN dropout)
            # needs reset_faults
            if a.state in (la.OFFLINE, la.ERROR, la.RESET) or \
                    (a.state == la.COMM_LOST and a.state_before_loss != la.FAULT):
                self._start_device(a)
        not_ready = [f"{d.name} ({d.state}: {d.last_error})" for d in self.drives.values() if d.state != sd.READY]
        not_ready += [f"{a.name} ({a.state}: {a.last_error})" for a in self.steering.values() if a.state != la.READY]
        if not_ready:
            return self._abort_enable("not ready: " + "; ".join(not_ready))
        try:
            with ThreadPoolExecutor(max_workers=max(1, len(self.drives))) as pool:   # all at once, as the old code
                list(pool.map(lambda d: d.precharge(), self.drives.values()))
            for d in self.drives.values():
                self._check_cancel()
                d.release_brake()
            for d in self.drives.values():
                self._check_cancel()
                d.switch_on()
            self._check_cancel()
            bad = [d.name for d in self.drives.values() if d.state != sd.ENABLED]
            bad += [a.name for a in self.steering.values() if a.state != la.READY]
            if bad:
                raise sd.DriveStepError("not on after the switch-on (restarted or faulted?): " + ", ".join(bad))
        except sd.Cancelled:
            return self._abort_enable("stopped (STOP or disable pressed, or shutting down)")
        except Exception as exc:  # noqa: BLE001 - DriveStepError or anything unexpected: everything off again
            return self._abort_enable(str(exc))
        self._wheel_cmd_time = {}
        self.last_error = ""
        self._set_state(ENABLED, "drives on, brakes released: you can drive")

    def _enable_cancelled(self):
        return self.stop_latched or self._shutting_down or self._disable_pending

    def _check_cancel(self):
        if self._enable_cancelled():
            raise sd.Cancelled("enable stopped")

    def _abort_enable(self, reason):
        self.last_error = f"enable failed: {reason}"
        self._log("error", f"[driver] {self.last_error}")
        self._switch_off(wait_stop=False)
        self._set_state(READY, "enable failed, everything switched off again")

    def _switch_off(self, wait_stop=True):
        """Wheels to 0 -> wait until stopped -> brakes on -> control word 0x000D; steering/lift stop.
        Returns the names of the started drives that did NOT confirm brake on + 0x000D (no answer).

        The old disable (DS402_driver.cpp:31-68) was 0x000D on all drives at once. The brake is
        applied first (V1 applied it on exit), so a wheel can never roll with the power stage off."""
        started = [d for d in self.drives.values() if d.started]
        reachable = [d for d in started if d.state not in (sd.RESET, sd.COMM_LOST)]
        if reachable:
            # speed 0 by SDO first: also reaches a drive that ignores command PDOs (left NMT operational)
            with ThreadPoolExecutor(max_workers=len(reachable)) as pool:
                list(pool.map(lambda d: d.zero_speed(), reachable))
        for d in self.drives.values():
            d.target_rad_s = 0.0
        if wait_stop:
            deadline = time.monotonic() + STOP_WAIT_S
            while time.monotonic() < deadline:
                now = time.monotonic()
                # only a fresh speed counts (a stale 0 must not end the wait while the wheel still turns)
                speeds = [d.velocity_rad_s() if d.velocity_time and now - d.velocity_time <= 0.3 else None
                          for d in self.drives.values() if d.state == sd.ENABLED]
                if all(v is not None and abs(v) < STOPPED_RAD_S for v in speeds):
                    break
                time.sleep(0.05)
        for d in started:
            if d not in reachable:
                # 0x000D in the cyclic command PDO: a drive that is silent now (CAN dropout) is
                # switched off as soon as it listens again (it is secured once it answers)
                d.controlword = co.CW_DISABLE
        braked, disabled = [], {}
        if started:
            with ThreadPoolExecutor(max_workers=len(started)) as pool:   # all drives at once
                braked = list(pool.map(lambda d: d.apply_brake(), started))   # always written, never trusted
            with ThreadPoolExecutor(max_workers=max(1, len(reachable))) as pool:
                disabled = dict(zip(reachable, pool.map(lambda d: d.disable(), reachable)))
        for a in self.linaks():
            a.stop()
        self._steer_mm.clear()
        self._lift_code = None
        # a drive in fault has its power stage off and drops its outputs itself (its brake write is refused)
        not_off = [d.name for d, ok in zip(started, braked)
                   if (not ok and d.cia402() not in (co.FAULT, co.FAULT_REACTION)) or not disabled.get(d, False)]
        if not_off:
            self._log("error", f"[driver] NOT CONFIRMED OFF: {', '.join(not_off)} did not confirm brake on + "
                               "0x000D (no answer or refused): they may still be ON with the brake released and "
                               "their last speed. Switch their power off")
        return not_off

    def _job_fault_off(self):
        """After a fault stop: brakes on and drives off (fault_stop stays set until reset_faults)."""
        if self.state == ENABLED:
            self._set_state(DISABLING, "fault stop: brakes on, drives off")
            not_off = self._switch_off(wait_stop=True)
            self._set_state(READY, "fault stop: " + (f"{', '.join(not_off)} NOT confirmed off" if not_off
                                                      else "drives off, brakes on")
                            + ". Fix the cause, reset_faults, enable")

    def _job_disable(self):
        # cleared at the start: a disable pressed while this one runs (after an enable was queued)
        # stays pending, cancels that enable and runs again
        self._disable_pending = False
        self._set_state(DISABLING)
        not_off = self._switch_off(wait_stop=True)
        self._set_state(READY, f"{', '.join(not_off)} NOT confirmed off" if not_off else "drives off, brakes on")

    def _job_reset_faults(self):
        """Fault reset on every faulty drive, clear LINAK errors, restart what lost communication."""
        was_enabled = self.state == ENABLED
        self._set_state(DISABLING, "reset faults: everything off first (brakes on)")
        self._switch_off(wait_stop=was_enabled)
        self._set_state(READY)
        for d in self.drives.values():
            if d.state == sd.FAULT and d.started and d.nmt_state == 0x05:
                if d.fault_reset():
                    d.apply_brake()             # refused while in fault: write it now that the fault is gone
                    d.set_state(sd.READY, "fault cleared")
                else:
                    self._log("error", f"[driver] {d.name}: fault still active ({', '.join(d.active_faults)}). "
                                       "Some Sevcon faults only clear after switching the drive's logic "
                                       "power off and on.")
            elif d.state != sd.READY:
                self._start_device(d)
        for a in self.linaks():
            if a.state == la.FAULT:
                a.clear_errors()
            elif a.state != la.READY:
                self._start_device(a)
        bad = [x.name for x in list(self.drives.values()) if x.state != sd.READY]
        bad += [x.name for x in self.linaks() if x.state != la.READY]
        self.fault_stop, self.fault_reason = False, ""
        self.last_error = f"still not ready: {', '.join(bad)}" if bad else ""
        self._log("warning" if bad else "info", "[driver] reset faults done"
                  + (f"; {self.last_error}" if bad else ": press Options (or call ~/enable) to drive"))

    def _job_secure(self, drive):
        """A drive that should be off has its brake released or is still on (e.g. it came back after
        a CAN dropout while driving): brake on and 0x000D."""
        if self.state == READY and drive.started and drive.state in (sd.READY, sd.FAULT):
            self._log("warning", f"[driver] {drive.name} is not fully off (brake output or power stage still on): "
                                 "brake on, switching it off")
            drive.controlword = co.CW_DISABLE
            drive.apply_brake()
            drive.disable()

    def _job_restart(self, device):
        """A device rebooted (boot-up frame): start it again (a Sevcon lost its login)."""
        self._start_device(device)

    # ======================================================================== service requests
    def request_enable(self):
        """~/enable (PS4 Options). Returns (accepted, message)."""
        if self.state in (OFF, STARTING):
            return False, "the driver is still starting: wait for READY"
        if self.fault_stop:
            return False, f"fault stop active ({self.fault_reason}): call ~/reset_faults first"
        with self._lock:
            disabling = "disable" in self._queued or self.busy_job == "disable"
        if disabling:                          # STOP / Share just pressed: let the switch-off finish first
            return False, "a disable is still running: press enable again when it is done"
        self.stop_latched = False              # a STOP pressed after this cancels the enable again
        self._disable_pending = False          # so does a disable pressed after this
        if self.state == ENABLED:
            return True, "already enabled (stop cleared)"
        if self.busy_job == "enable" or not self._queue_job("enable", self._job_enable):
            return True, "enable already running"
        return True, "enable started: watch the log"

    def request_disable(self):
        """~/disable (PS4 Share). A running enable stops first."""
        self._disable_pending = True           # cleared when a disable job starts
        self._queue_job("disable", self._job_disable, again_if_running=True)
        return True, "disable started: wheels to 0, brakes on, drives off"

    def request_reset_faults(self):
        """~/reset_faults."""
        self._queue_job("reset faults", self._job_reset_faults)
        return True, "fault reset started; then enable again"

    def request_stop_all(self):
        """~/stop_all (PS4 Circle): every wheel to 0 now, steering and lift stop. Latched until enable."""
        self.stop_latched = True
        for d in self.drives.values():
            d.target_rad_s = 0.0
        for a in self.linaks():
            a.stop()
        self._steer_mm.clear()
        self._lift_code = None
        self._log("warning", "[driver] STOP ALL: wheels 0, steering and lift stopped (enable to continue)")
        return True, "everything stopped; enable to drive again"

    # ======================================================================== commands from topics
    def set_wheel_speed(self, wheel, rad_s):
        """Wheel speed in rad/s (+ = forward)."""
        d = self.drives.get(wheel)
        if d is None or rad_s is None or not math.isfinite(rad_s):
            return
        d.target_rad_s = float(rad_s)
        self._wheel_cmd_time[wheel] = time.monotonic()

    def set_steering_angle(self, wheel, angle_rad):
        """Steering angle in rad (+ = wheel turned left). Outside the 0-300 mm stroke -> rejected."""
        act = self.steering.get(wheel)
        if act is None or angle_rad is None or not math.isfinite(angle_rad):
            return
        mm = steering_rad_to_mm(angle_rad, act.polarity, act.offset_rad)
        if not 0.0 <= mm <= STEERING_STROKE_MM:
            # the old steering controller skipped the whole set of four (steering_controller.cpp:206-217, silently:
            # issue K-17): the other wheels' new targets are dropped too, so all four keep their last target
            self._steer_mm.clear()
            self._log_throttled(f"steer_{wheel}", "error",
                                f"steering {wheel}: {angle_rad:+.3f} rad = {mm:.1f} mm is outside the "
                                f"0-{STEERING_STROKE_MM:.0f} mm stroke: rejected")
            return
        self._steer_mm[wheel] = (mm, time.monotonic())

    def set_lift_mm(self, mm):
        """One height target for all four lift actuators (as V1)."""
        if not self.lift or mm is None or not math.isfinite(mm):
            return
        if not self.cfg.lift_min_mm <= mm <= LIFT_STROKE_MM:
            self._log_throttled("lift", "error", f"lift target {mm:.0f} mm rejected: allowed "
                                                 f"{self.cfg.lift_min_mm:.0f}-{LIFT_STROKE_MM:.0f} mm")
            return
        self._lift_code = mm_to_linak_code(mm)

    # ======================================================================== loops
    def motion_allowed(self):
        """Wheels, steering and lift may only move when this is True."""
        return (self.state == ENABLED and not self.stop_latched and not self.fault_stop
                and all(d.state == sd.ENABLED for d in self.drives.values())
                and all(a.state == la.READY for a in self.steering.values()))

    def _control_loop(self):
        next_t = time.monotonic()
        while self._running:
            try:
                self.control_step(time.monotonic())
                if self.heartbeat_on:
                    # only after a complete cycle: a loop that keeps failing must not look alive
                    self.can_if.send(co.heartbeat_cob_id(LINAK_MASTER_NODE_ID), b"\x05")
            except Exception as exc:  # noqa: BLE001 - keep the loop alive and report
                self._log_throttled("control", "error", f"control loop error: {exc!r}")
            next_t += CONTROL_PERIOD_S
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()

    def control_step(self, now):
        """One 50 ms cycle: supervision, then command PDOs (the loop then sends the PC heartbeat)."""
        for dev in list(self.drives.values()) + self.linaks():
            dev.supervise(now)
        if self.state == ENABLED and not self.fault_stop:
            # A wheel drive or a steering actuator stopped working while driving: stop everything
            # (the old code raised a "software error" and stopped the whole stack the same way).
            bad = [d for d in self.drives.values() if d.state != sd.ENABLED]
            bad += [a for a in self.steering.values() if a.state != la.READY]
            if bad:
                self.fault_stop = True
                self.fault_reason = "; ".join(f"{x.name} {x.state}: {x.last_error}" for x in bad)
                self._log("error", f"[driver] FAULT STOP, everything stops: {self.fault_reason}. "
                                   "Fix the cause, call ~/reset_faults, then enable.")
                for d in bad:
                    if isinstance(d, sd.SevconDrive) and d.state == sd.FAULT:
                        self._queue_job(f"fault list {d.name}", d.read_fault_list)
                self._queue_job("fault switch-off", self._job_fault_off, urgent=True)
        for dev in list(self.drives.values()) + self.linaks():   # after the fault check: switch-off goes first
            if dev.state == "RESET" and self.state not in (OFF, STARTING):     # it rebooted: start it again
                self._queue_job(f"restart {dev.name}", lambda d=dev: self._job_restart(d))
        if self.state == READY:
            for d in self.drives.values():         # everything should be off now: check it is
                in_fault = d.cia402() in (co.FAULT, co.FAULT_REACTION)   # a drive in fault drops its outputs itself
                if d.started and d.state in (sd.READY, sd.FAULT) and now - self._secure_time.get(d.name, -1e9) > 2.0 \
                        and ((d.brake_released and not in_fault)
                             or d.controlword not in (co.CW_DISABLE, co.CW_DISABLE_VOLTAGE, co.CW_FAULT_RESET)
                             or d.cia402() in (co.OPERATION_ENABLED, co.SWITCHED_ON)):
                    self._secure_time[d.name] = now          # at most every 2 s per drive
                    self._queue_job(f"secure {d.name}", lambda dr=d: self._job_secure(dr), urgent=True)
        motion = self.motion_allowed()
        if self._motion_was_allowed and not motion:
            for a in self.linaks():             # motion just stopped: steering and lift stop too
                a.stop()
        self._motion_was_allowed = motion
        # wheel drives
        for w, d in self.drives.items():
            t = self._wheel_cmd_time.get(w)
            if t is None or now - t > WHEEL_COMMAND_TIMEOUT_S:
                if t is not None and d.target_rad_s != 0.0:
                    self._log_throttled(f"timeout_{w}", "warning",
                                        f"{d.name}: no speed command for {WHEEL_COMMAND_TIMEOUT_S} s -> 0")
                d.target_rad_s = 0.0
            payload = d.command_pdo(motion)
            if payload is not None:
                self.can_if.send(co.command_cob_id(d.node), payload)
        if not motion:
            return
        # steering: all actuators move together, or none (old steering_controller.cpp:149-254)
        fresh = {w: mm for w, (mm, t) in dict(self._steer_mm).items() if now - t <= STEERING_COMMAND_TIMEOUT_S}
        if self.steering and set(fresh) >= set(self.steering) and \
                all(a.state == la.READY for a in self.steering.values()):
            speeds = synchronised_speeds({w: fresh[w] for w in self.steering},
                                         {w: a.position_mm for w, a in self.steering.items()},
                                         LINAK_MAX_SPEED, LINAK_MIN_SPEED)
            for w, a in self.steering.items():
                a.target_code, a.target_speed = mm_to_linak_code(fresh[w]), speeds[w]
        for a in self.linaks():
            if a in self.lift:
                a.target_code = self._lift_code if a.state == la.READY else None
            payload = a.command_pdo()
            if payload is not None:
                self.can_if.send(co.command_cob_id(a.node), payload)

    def _sdo_loop(self, drive):
        while self._running:
            time.sleep(0.05)
            try:
                drive.sdo_step(time.monotonic())
            except Exception as exc:  # noqa: BLE001 - this thread must never die
                self._log_throttled(f"sdo_{drive.name}", "error", f"{drive.name}: SDO loop error: {exc!r}")

    # ======================================================================== shutdown
    def shutdown(self):
        """Wheels 0 -> brakes on -> drives off -> steering/lift STOP -> SYNC off -> heartbeat off."""
        if self.state == OFF:
            return
        self._log("info", "[driver] shutting down")
        self._shutting_down = True             # a running enable stops at its next step
        self.stop_latched = True
        try:
            while True:
                self._jobs.get_nowait()        # drop jobs that have not started
        except queue.Empty:
            pass
        with self._lock:
            self._queued.clear()
        deadline = time.monotonic() + 15.0     # a running job (e.g. make-safe at start-up) finishes first
        while self.busy_job and time.monotonic() < deadline:
            time.sleep(0.05)
        self._set_state(DISABLING, "shutting down")
        not_off = ["?"]
        try:
            not_off = self._switch_off(wait_stop=True)
        except Exception as exc:  # noqa: BLE001
            self._log("error", f"[driver] error while switching off: {exc!r}")
        self._running = False
        for thread in self._threads:
            thread.join(timeout=1.0)
        self.can_if.close()                    # also stops SYNC (the heartbeat stopped with the control loop)
        self._set_state(OFF, "shutdown complete" + (": drives NOT confirmed off, see above" if not_off else ""))

    # ======================================================================== status
    @staticmethod
    def _fresh_drive(d, now):
        """Only fresh feedback is published (a silent drive must not report its last speed forever:
        odometry would drift and vehicle_control would think the wheel still turns)."""
        return (d is not None and d.velocity_time is not None and now - d.velocity_time <= FEEDBACK_MAX_AGE_S
                and d.state not in (sd.OFFLINE, sd.COMM_LOST, sd.RESET, sd.ERROR))

    @staticmethod
    def _fresh_linak(a, now):
        return (a is not None and a.last_feedback is not None and now - a.last_feedback <= FEEDBACK_MAX_AGE_S
                and a.state not in (la.OFFLINE, la.COMM_LOST, la.RESET, la.ERROR))

    def snapshot(self):
        """Everything the ROS node publishes."""
        now = time.monotonic()
        wheels = {}
        for w in WHEELS:
            d, a = self.drives.get(w), self.steering.get(w)
            wheels[w] = {"speed_rad_s": d.velocity_rad_s() if self._fresh_drive(d, now) else None,
                         "angle_rad": a.angle_rad() if self._fresh_linak(a, now) else None}
        return {
            "state": self.state, "busy": self.busy_job, "motion_allowed": self.motion_allowed(),
            "stop_latched": self.stop_latched, "fault_stop": self.fault_stop,
            "fault_reason": self.fault_reason, "last_error": self.last_error,
            "bus": self.can_if.stats(), "wheels": wheels,
            "lift_mm": [a.position_mm if self._fresh_linak(a, now) else None for a in self.lift],
            "devices": [d.status(now) for d in self.drives.values()] + [a.status(now) for a in self.linaks()],
        }
