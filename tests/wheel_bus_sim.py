"""Simulator of the robot's wheel CAN bus for OFFLINE tests (pure Python + python-can).

It behaves like 4 Sevcon Gen4 drives (nodes 1-4), 4 LINAK steering actuators
(5-8) and optionally the 4 frame-height LINAKs (9-12), as far as the driver
needs, following the Sevcon README and the old Nexus code:

Sevcon (README 2, 5, 6, 7, 9):
- boots in pre-operational with access level 0; protected writes (0x1017,
  0x6083, 0x5180, 0x6C11) are refused with abort 0x08000022 until the password
  is written to 0x5000/2; 0x6060 writes are refused (mode is stored: 0x6061 = 3);
- heartbeat 0x700+id at the 0x1017 period (stored value 0 = none until set);
- NMT Start/Stop/Reset; a reset or reboot sends a boot-up frame and drops the login;
- command PDO 0x200+id (control word, target rpm, max torque) when operational;
  status 0x280+id (bytes 6-7) and speed 0x480+id (bytes 4-7) on every SYNC;
- precharge: 0x5180 = 1 ramps 0x6079 above 0x5821 in ~0.4 s;
- CiA 402 state machine; "Operation enabled" only with main power on
  (``main_power``: True = the PLC/someone has switched it on, as on the robot today);
- fault injection: EMCY 0x80+id with the Sevcon fault ID in bytes 3-4, status
  bit 3, fault list 0x5300/0x5610 (segmented string), brake output forced off.
LINAK (old linak_node.cpp, V1 behaviour):
- needs NMT Start and a master heartbeat (consumer 0x1016/1); without it for the
  configured time -> error code 8 and it stops;
- powers up with error code 1 ("need stop command") until a STOP is received;
- moves toward the commanded position at the commanded speed byte;
- status PDO 0x180+id every 0x1800/5 ms.

It is NEVER meant for a real bus. As a command
(``python3 wheel_bus_sim.py --channel can0 --config <wheel_system.yaml>``) it runs on a
SocketCAN interface only if the kernel says it is virtual (``ip -details -json link show``:
info_kind "vcan"), whatever its name: a virtual "can0" is allowed (the robot's real setup),
a real adapter is refused. python-can's "virtual" and "udp_multicast" buses are always allowed.
It is a test tool only and is NOT part of the robot packages.
"""

import argparse
import json
import struct
import subprocess
import threading
import time

import can

ABORT_STATE = 0x08000022
ABORT_NO_OBJECT = 0x06020000
ABORT_READ_ONLY = 0x06010002
ABORT_WRITE_ONLY = 0x06010001


def _abort(index, sub, code):
    return bytes((0x80, index & 0xFF, index >> 8, sub)) + struct.pack("<I", code)


def _upload_reply(index, sub, value, size):
    cmd = {1: 0x4F, 2: 0x4B, 3: 0x47, 4: 0x43}[size]
    return bytes((cmd, index & 0xFF, index >> 8, sub)) + int(value).to_bytes(
        4, "little", signed=value < 0)


def _ack(index, sub):
    return bytes((0x60, index & 0xFF, index >> 8, sub, 0, 0, 0, 0))


class SimDevice:
    """Common parts: node ID, NMT state, SDO server and heartbeat."""

    def __init__(self, sim, node_id):
        self.sim = sim
        self.node_id = node_id
        self.nmt = 0x7F
        self.od = {}        # (index, sub) -> (value, size, access) access in r, w, rw
        self.heartbeat_ms = 0
        self._last_hb = 0.0
        self._seg = None    # segmented upload state
        self.muted = False  # True = cut off from the bus (CAN dropout): sends and hears nothing

    def send(self, cob, data):
        if not self.muted:
            self.sim.send(cob, data)

    def boot(self):
        self.nmt = 0x7F
        self.send(0x700 + self.node_id, b"\x00")

    def tick(self, now):
        if self.heartbeat_ms > 0 and now - self._last_hb >= self.heartbeat_ms / 1000.0:
            self._last_hb = now
            self.send(0x700 + self.node_id, bytes((self.nmt,)))

    def on_nmt(self, cmd):
        if cmd == 0x01:
            self.nmt = 0x05
        elif cmd == 0x02:
            self.nmt = 0x04
        elif cmd == 0x80:
            self.nmt = 0x7F
        elif cmd in (0x81, 0x82):
            self.reboot()

    def reboot(self):
        self.boot()

    # SDO server -----------------------------------------------------------------
    def on_sdo(self, data):
        cmd = data[0]
        index = data[1] | (data[2] << 8)
        sub = data[3]
        ccs = cmd >> 5
        if ccs == 3 and self._seg is not None:          # upload segment request
            return self._next_segment(cmd)
        if cmd == 0x40:
            return self.sdo_read(index, sub)
        if ccs == 1:                                    # expedited download
            n = 4 - ((cmd >> 2) & 3) if cmd & 0x01 else 4
            value = int.from_bytes(data[4:4 + n], "little")
            return self.sdo_write(index, sub, value, n)
        return _abort(index, sub, 0x05040001)

    def sdo_read(self, index, sub):
        entry = self.od.get((index, sub))
        if entry is None:
            return _abort(index, sub, ABORT_NO_OBJECT)
        value, size, access = entry
        if access == "w":
            return _abort(index, sub, ABORT_WRITE_ONLY)
        if isinstance(value, str):
            raw = value.encode()
            if len(raw) <= 4:
                return bytes((0x43 | ((4 - len(raw)) << 2) | 0x02, index & 0xFF, index >> 8, sub)) + raw.ljust(4, b"\0")
            self._seg = {"data": raw, "pos": 0, "toggle": 0}
            return bytes((0x41, index & 0xFF, index >> 8, sub)) + struct.pack("<I", len(raw))
        return _upload_reply(index, sub, value, size)

    def _next_segment(self, cmd):
        seg = self._seg
        toggle = (cmd >> 4) & 1
        chunk = seg["data"][seg["pos"]:seg["pos"] + 7]
        seg["pos"] += len(chunk)
        last = seg["pos"] >= len(seg["data"])
        unused = 7 - len(chunk)
        reply = bytes(((toggle << 4) | (unused << 1) | (1 if last else 0),)) + chunk.ljust(7, b"\0")
        if last:
            self._seg = None
        return reply

    def sdo_write(self, index, sub, value, size):
        entry = self.od.get((index, sub))
        if entry is None:
            return _abort(index, sub, ABORT_NO_OBJECT)
        old, osize, access = entry
        if access == "r":
            return _abort(index, sub, ABORT_READ_ONLY)
        self.od[(index, sub)] = (value, osize, access)
        return _ack(index, sub)


class SimSevcon(SimDevice):
    """One simulated Sevcon Gen4 drive."""

    PROTECTED = {(0x1017, 0), (0x6083, 0), (0x5180, 0), (0x6C11, 2)}

    def __init__(self, sim, node_id, password):
        super().__init__(sim, node_id)
        self.password = password
        self.access = 0
        self.state = 0x40            # Switch on disabled
        self.controlword = 0
        self.target_rpm = 0
        self.velocity = 0.0
        self.cap = 0.0
        self.precharging = False
        self.brake_output = 0
        self.faults = []
        self.latched = False
        self.status_extra = 0
        self.writes = []             # (index, sub, value) log for tests
        self.sdo_speed_writes = 0
        self.nmt_starts = 0
        self.refuse_when_operational = set()   # (index, sub) writes refused in NMT operational (Gen4 habit)
        self._last_t = time.monotonic()
        self._build_od()

    def _build_od(self):
        self.od = {
            (0x1000, 0): (0xFFFF0192, 4, "r"),
            (0x1005, 0): (0x80, 4, "rw"),
            (0x1016, 1): (0, 4, "rw"),
            (0x1017, 0): (0, 2, "rw"),
            (0x5000, 1): (0, 1, "r"),
            (0x5000, 2): (0, 2, "w"),
            (0x5300, 1): (0, 2, "r"),
            (0x5300, 2): (0, 2, "rw"),
            (0x5300, 3): (0, 2, "r"),
            (0x5610, 1): (0, 2, "rw"),
            (0x5610, 2): ("", 0, "r"),
            (0x5800, 0): (0, 1, "rw"),
            (0x5821, 0): (0x00A0, 2, "rw"),
            (0x5180, 0): (0, 1, "w"),
            (0x5902, 0): (0, 1, "rw"),
            (0x6040, 0): (0, 2, "rw"),
            (0x6041, 0): (0x40, 2, "r"),
            (0x6061, 0): (3, 1, "r"),
            (0x6060, 0): (3, 1, "rw"),
            (0x606C, 0): (0, 4, "r"),
            (0x6079, 0): (0, 4, "r"),
            (0x6083, 0): (0x7FFF, 4, "rw"),
            (0x6C11, 2): (0, 2, "rw"),
            (0x60FF, 0): (0, 4, "rw"),
            # stored command PDO (README 6.3): RPDO1 COB-ID 0x200+id, control word / target speed / torque
            (0x1400, 1): (0x200 + self.node_id, 4, "rw"),
            (0x1600, 0): (3, 1, "rw"),
            (0x1600, 1): (0x60400010, 4, "rw"),
            (0x1600, 2): (0x60FF0020, 4, "rw"),
            (0x1600, 3): (0x60720010, 4, "rw"),
        }
        for k in range(1, 5):
            self.od[(0x1400 + k, 1)] = (0x80000000 | (0x300 + 0x100 * k + self.node_id), 4, "rw")
        # stored status / speed PDOs (old sevcon_node.cpp:75,87): status word in bytes 6-7, speed in 4-7
        tpdos = {1: (0x280, [0x60780010, 0x60770010, 0x60790010, 0x60410010]),
                 3: (0x480, [0x60780010, 0x60770010, 0x606C0020])}
        for k in range(5):
            cob, entries = tpdos.get(k, (0x80000000 | (0x180 + 0x100 * k), []))
            self.od[(0x1800 + k, 1)] = ((cob + self.node_id) if k in tpdos else cob, 4, "rw")
            self.od[(0x1A00 + k, 0)] = (len(entries), 1, "rw")
            for i, e in enumerate(entries, 1):
                self.od[(0x1A00 + k, i)] = (e, 4, "rw")

    @property
    def statusword(self):
        return (self.state | self.status_extra) & 0xFFFF

    def reboot(self):
        self.access = 0
        self.state = 0x40
        self.controlword = 0
        self.target_rpm = 0
        self.velocity = 0.0
        self.cap = 0.0
        self.precharging = False
        self.brake_output = 0
        self.heartbeat_ms = 0
        if not self.latched:
            self.faults = []
            self.status_extra = 0
        self._build_od()
        self.boot()

    # SDO overrides --------------------------------------------------------------
    def sdo_read(self, index, sub):
        dynamic = {
            (0x5000, 1): self.access,
            (0x6041, 0): self.statusword,
            (0x606C, 0): int(round(self.velocity)),
            (0x6079, 0): int(self.cap),
            (0x5300, 1): len(self.faults),
            (0x6040, 0): self.controlword,
            (0x1017, 0): self.heartbeat_ms,
            (0x6C11, 2): self.brake_output,
        }
        if (index, sub) == (0x5300, 3):
            pos = self.od[(0x5300, 2)][0]
            fid = self.faults[pos] if pos < len(self.faults) else 0
            return _upload_reply(index, sub, fid, 2)
        if (index, sub) == (0x5610, 2):
            fid = self.od[(0x5610, 1)][0]
            self.od[(0x5610, 2)] = (f"Sim fault 0x{fid:04X} description", 0, "r")
        if (index, sub) in dynamic:
            _v, size, access = self.od[(index, sub)]
            if access == "w":
                return _abort(index, sub, ABORT_WRITE_ONLY)
            return _upload_reply(index, sub, dynamic[(index, sub)], size)
        return super().sdo_read(index, sub)

    def sdo_write(self, index, sub, value, size):
        self.writes.append((index, sub, value))
        if (index, sub) == (0x5000, 2):
            if value == self.password:
                self.access = 4
            return _ack(index, sub)
        if (index, sub) == (0x6060, 0):
            return _abort(index, sub, ABORT_STATE)       # mode is stored, never written
        if (index, sub) in self.PROTECTED and self.access < 4:
            return _abort(index, sub, ABORT_STATE)
        if (index, sub) in self.refuse_when_operational and self.nmt == 0x05:
            return _abort(index, sub, ABORT_STATE)
        if (index, sub) == (0x1017, 0):
            self.heartbeat_ms = value
        elif (index, sub) == (0x5180, 0) and value == 1:
            self.precharging = True
        elif (index, sub) == (0x6C11, 2):
            if self.state == 0x08:
                return _abort(index, sub, ABORT_STATE)
            self.brake_output = value
        elif (index, sub) == (0x6040, 0):
            self.apply_controlword(value)
        elif (index, sub) == (0x60FF, 0):
            self.target_rpm = value - (1 << 32) if value & 0x80000000 else value
            self.sdo_speed_writes += 1
        return super().sdo_write(index, sub, value, size)

    # CiA 402 -------------------------------------------------------------------
    def apply_controlword(self, cw):
        prev = self.controlword
        self.controlword = cw
        if self.state == 0x08:
            if cw & 0x80 and not prev & 0x80 and not self.latched:
                self.state = 0x40
                self.faults = []
                self.status_extra = 0
            return
        if not cw & 0x02 or (cw & 0x0F) == 0:
            self.state = 0x40
            return
        low = cw & 0x0F
        if low == 0x06:
            self.state = 0x21
        elif low == 0x07 and self.state in (0x21, 0x27):
            self.state = 0x23
        elif low == 0x0F and self.state in (0x23, 0x27):
            if self.sim.main_power and self.cap >= 0x00A0:
                self.state = 0x27

    def on_rpdo(self, data):
        if self.nmt != 0x05 or len(data) < 8:
            return
        cw = data[0] | (data[1] << 8)
        self.target_rpm = int.from_bytes(data[2:6], "little", signed=True)
        if cw != self.controlword:
            self.apply_controlword(cw)

    def on_sync(self):
        if self.nmt != 0x05:
            return
        self.send(0x280 + self.node_id, bytes(6) + struct.pack("<H", self.statusword))
        self.send(0x480 + self.node_id, bytes(4) + struct.pack("<i", int(round(self.velocity))))

    def tick(self, now):
        super().tick(now)
        dt = now - self._last_t
        self._last_t = now
        if self.precharging:
            self.cap = min(48 * 16, self.cap + dt * 48 * 16 / 0.4)
        if self.sim.main_power:                      # main contactor closed: battery on the capacitor
            self.cap = 48 * 16
        if not self.sim.main_power and not self.precharging:
            self.cap = max(0.0, self.cap - dt * 50)
        target = self.target_rpm if self.state == 0x27 else 0
        step = 3000.0 * dt
        if self.velocity < target:
            self.velocity = min(target, self.velocity + step)
        else:
            self.velocity = max(target, self.velocity - step)

    def inject_fault(self, fault_id, latched=False, quick_stop_bit=True):
        """Fault: EMCY with the Sevcon fault ID, status bit 3, brake output forced off."""
        self.faults = [fault_id]
        self.latched = latched
        self.state = 0x08
        self.status_extra = 0x20 if quick_stop_bit else 0   # 0x28: the case V1 missed
        self.brake_output = 0
        self.send(0x80 + self.node_id, bytes((0x00, 0x10, 0x01)) + struct.pack("<H", fault_id) + bytes(3))


class SimLinak(SimDevice):
    """One simulated LINAK actuator."""

    FULL_SPEED_MM_S = 40.0

    def __init__(self, sim, node_id, start_mm=66.0, stroke=300.0):
        super().__init__(sim, node_id)
        self.position = start_mm
        self.stroke = stroke
        self.target = None
        self.speed = 0xFB
        self.error = 1          # power-on block: needs a STOP
        self.master_seen = None
        self.started_monitor = None
        self.flags = 0
        self.commands = []
        self._last_tpdo = 0.0
        self._last_t = time.monotonic()
        self.od = {
            (0x1016, 1): (0, 4, "rw"),
            (0x1017, 0): (0, 2, "rw"),
            (0x1800, 5): (250, 2, "rw"),
            (0x4000, 1): (57, 1, "rw"),
            (0x4000, 2): (57, 1, "rw"),
        }

    def reboot(self):
        self.od[(0x1016, 1)] = (0, 4, "rw")
        self.error = 1
        self.target = None
        self.boot()

    def on_master_heartbeat(self, master):
        consumer = self.od[(0x1016, 1)][0]
        if consumer and (consumer >> 16) == master:
            self.master_seen = time.monotonic()

    def on_rpdo(self, data):
        if self.nmt != 0x05 or len(data) < 6:
            return
        code = data[0] | (data[1] << 8)
        self.commands.append(code)
        if code == 0xFB00:          # clear error
            if self.error not in (0,):
                self.error = 1
            self.target = None
        elif code == 0xFB03:        # stop
            if self.error == 1:
                self.error = 0
            self.target = None
        elif code < 0xFB00:
            if self.error == 0:
                self.target = code / 10.0
                self.speed = data[3]

    def tick(self, now):
        super().tick(now)
        dt = now - self._last_t
        self._last_t = now
        consumer = self.od[(0x1016, 1)][0]
        if self.nmt == 0x05 and consumer:
            timeout = (consumer & 0xFFFF) / 1000.0
            if self.started_monitor is None:
                self.started_monitor = now
            last = self.master_seen or self.started_monitor
            if now - last > timeout and self.error == 0:
                self.error = 8
                self.target = None
        self.flags = 0
        if self.target is not None and self.error == 0:
            pct = 1.0 if self.speed == 0xFB else self.speed / 200.0
            step = self.FULL_SPEED_MM_S * pct * dt
            diff = self.target - self.position
            if abs(diff) <= step:
                self.position = self.target
            else:
                self.position += step if diff > 0 else -step
                self.flags = 0x08 if diff > 0 else 0x10
        period = self.od[(0x1800, 5)][0] / 1000.0
        if self.nmt == 0x05 and period > 0 and now - self._last_tpdo >= period:
            self._last_tpdo = now
            code = int(round(self.position * 10))
            self.send(0x180 + self.node_id, struct.pack("<HBBB", code, 20 if self.flags else 0,
                                                        self.flags, self.error) + bytes(3))


class WheelBusSimulator:
    """All simulated devices on one python-can bus."""

    def __init__(self, interface="virtual", channel="sim", password=1, lift=True, bus=None,
                 master_heartbeat_node=69):
        self.bus = bus or can.Bus(interface=interface, channel=channel, receive_own_messages=False)
        self.main_power = True         # main power normally already on (V1 situation)
        self.sync_count = 0
        self.master_ids_seen = set()   # heartbeat node IDs received from the PC side
        self.master_heartbeat_node = master_heartbeat_node
        self.sevcons = {n: SimSevcon(self, n, password) for n in (1, 2, 3, 4)}
        self.linaks = {n: SimLinak(self, n) for n in (5, 6, 7, 8)}
        if lift:
            for n in (9, 10, 11, 12):
                self.linaks[n] = SimLinak(self, n, start_mm=200.0, stroke=350.0)
        self.devices = {**self.sevcons, **self.linaks}
        self._lock = threading.Lock()
        self._dev_lock = threading.RLock()
        self._running = False
        self._threads = []

    def send(self, cob, data):
        msg = can.Message(arbitration_id=cob, data=bytes(data), is_extended_id=False)
        with self._lock:
            try:
                self.bus.send(msg)
            except can.CanError:
                pass

    def start(self):
        self._running = True
        for dev in self.devices.values():
            dev.boot()
        for target in (self._rx_loop, self._tick_loop):
            t = threading.Thread(target=target, daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._running = False
        for t in self._threads:
            t.join(timeout=1.0)
        self.bus.shutdown()

    def _tick_loop(self):
        while self._running:
            now = time.monotonic()
            with self._dev_lock:
                for dev in self.devices.values():
                    dev.tick(now)
            time.sleep(0.005)

    def _rx_loop(self):
        while self._running:
            try:
                msg = self.bus.recv(timeout=0.05)
            except (can.CanError, OSError):          # interface down: keep trying (like a real device)
                time.sleep(0.1)
                continue
            if msg is None or msg.is_error_frame:
                continue
            with self._dev_lock:
                self._dispatch(msg)

    def _dispatch(self, msg):
        cob = msg.arbitration_id
        data = bytes(msg.data)
        if cob == 0x000 and len(data) >= 2:
            for dev in self.devices.values():
                if data[1] in (0, dev.node_id) and not dev.muted:
                    dev.on_nmt(data[0])
            return
        if cob == 0x080:
            self.sync_count += 1
            for dev in self.sevcons.values():
                if not dev.muted:
                    dev.on_sync()
            return
        if 0x701 <= cob <= 0x77F:
            master = cob - 0x700
            self.master_ids_seen.add(master)
            for dev in self.linaks.values():
                dev.on_master_heartbeat(master)
            return
        node = cob & 0x7F
        func = cob & 0x780
        dev = self.devices.get(node)
        if dev is None or dev.muted:
            return
        if func == 0x600 and len(data) == 8:
            reply = dev.on_sdo(data)
            if reply is not None:
                self.send(0x580 + node, reply)
        elif func == 0x200:
            dev.on_rpdo(data)


def socketcan_kind(name):
    """Kernel link type of a network interface ('vcan', 'can', ...) or None if it does not exist."""
    out = subprocess.run(["ip", "-details", "-json", "link", "show", name], capture_output=True, text=True)
    if out.returncode != 0:
        return None
    return (json.loads(out.stdout)[0].get("linkinfo") or {}).get("info_kind")


def main(argv=None):
    """Run the simulator on a VIRTUAL interface (vcan) for the offline system test."""
    parser = argparse.ArgumentParser(description="Simulated Sevcon + LINAK wheel bus (vcan only)")
    parser.add_argument("--interface", default="socketcan")
    parser.add_argument("--channel", default="vcan0")
    parser.add_argument("--config", default="",
                        help="wheel_system.yaml: the simulated drives accept its sevcon_password")
    parser.add_argument("--password", type=int, default=0,
                        help="login value the simulated drives accept (instead of --config)")
    parser.add_argument("--no-lift", action="store_true", help="do not simulate nodes 9-12")
    parser.add_argument("--main-power", choices=("on", "off"), default="on",
                        help="off: the drives cannot be switched on (tests the 'no main power' message)")
    parser.add_argument("--fault-node", type=int, default=0, help="inject a fault on this Sevcon node")
    parser.add_argument("--fault-after", type=float, default=0.0, help="seconds after start")
    parser.add_argument("--fault-id", type=lambda s: int(s, 0), default=0x5103)
    args = parser.parse_args(argv)
    if args.interface == "socketcan":
        kind = socketcan_kind(args.channel)
        if kind != "vcan":
            parser.error(f"refusing to run on {args.channel}: kernel type is {kind!r}, not 'vcan' "
                         "(the simulator never runs on a real CAN adapter)")
    elif args.interface not in ("virtual", "udp_multicast"):
        parser.error("interface must be socketcan (vcan only), virtual or udp_multicast")
    password = args.password
    if args.config:
        import yaml  # python3-yaml, installed with ROS 2
        with open(args.config, encoding="utf-8") as f:
            password = int(yaml.safe_load(f)["wheel_driver"]["ros__parameters"]["sevcon_password"])
    if password <= 0:
        parser.error("give --config <wheel_system.yaml> or --password")
    sim = WheelBusSimulator(args.interface, args.channel, password, lift=not args.no_lift)
    sim.main_power = args.main_power == "on"
    sim.start()
    print(f"wheel bus simulator running on {args.interface}:{args.channel} (Ctrl-C to stop)")
    t0 = time.monotonic()
    faulted = False
    try:
        while True:
            time.sleep(0.1)
            if args.fault_node and not faulted and time.monotonic() - t0 > args.fault_after > 0:
                sim.sevcons[args.fault_node].inject_fault(args.fault_id)
                print(f"injected fault 0x{args.fault_id:04X} on node {args.fault_node}")
                faulted = True
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()


if __name__ == "__main__":
    main()
