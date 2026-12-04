# ROS 2 wheel driver overview: how it works, module by module

---

## 1. What it is

A new ROS 2 driver for the Nexus V3 robot's **wheel system**: the four wheel drives, the four steering actuators and
the four lift actuators on the robot's wheel CAN bus. It replaces the original ROS 1 wheel software for driving (the
arms, the PLC, GPS, cameras and autonomy are not part of it). It runs on a laptop with a PEAK PCAN-USB adapter, and
it can be driven with a PS4 controller or through ROS 2 topics.

### 1.1 Facts at a glance

| Item | Value | Where |
|---|---|---|
| Platform | Ubuntu 26.04, ROS 2 Lyrical, Python 3, `python3-can` (Ubuntu package); nothing installed with pip | `package.xml` files |
| CAN | `can0`, SocketCAN, **500 kbit/s**, PEAK PCAN-USB; the driver does not bring `can0` up | `config/wheel_system.yaml`, `driver/can_bus.py` |
| Wheel drives | 4 Sevcon Gen4, nodes **1 fr, 2 fl, 3 bl, 4 br**, profile velocity (mode 3), gear **144**, motor direction fr/br -1, fl/bl +1 | `driver/config.py` |
| Steering | 4 LINAK actuators, nodes **5 fr, 6 fl, 7 bl, 8 br**, stroke 300 mm, polarity fr +1, fl -1, bl +1, br -1 | `driver/config.py` |
| Lift | 4 LINAK actuators, nodes **9 fr, 10 fl, 11 bl, 12 br**, stroke 350 mm, targets 120-350 mm | `driver/config.py`, setting `lift_min_mm` |
| PC on the bus | node 69: heartbeat `0x745` (20 Hz), SYNC `0x080` (20 Hz) | `driver/wheel_driver.py` |
| Wheel geometry | half wheelbase 1.329 m, half track 1.031 m (3 wheel increments), wheel radius 0.395 m | `vehicle/kinematics.py`, settings |
| Speeds | 0.5 m/s, 0.2 rad/s, 1.5 rad/s per wheel; acceleration 0.15 m/s²; steering 0.35 rad/s | settings |
| Sevcon login | see `SEVCON_LOGIN.md`; the value is only in `config/wheel_system.yaml`, never in the code | |
| Power | **not switched by this software**: no PLC and no E-stop code; power comes from the robot's own circuit | design decision D14 |

---

## 2. The big picture

The diagrams are drawn by GitHub from the text (Mermaid). Colours: **blue** = people and their devices,
**green** = the driver's nodes, **orange** = hardware on the CAN bus.

### 2.1 What talks to what

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 70, "curve": "basis"}}}%%
flowchart TB
  subgraph YOU["&nbsp;&nbsp;People&nbsp;&nbsp;"]
    direction LR
    PS4["🎮 PS4 controller<br/><i>USB or Bluetooth</i>"]
    TERM["⌨️ Terminal<br/><i>ros2 topic / service</i>"]
  end

  subgraph ROS["&nbsp;&nbsp;Laptop · ROS 2 Lyrical&nbsp;&nbsp;"]
    direction TB
    JOY["joy_node<br/><i>/joy, 20 Hz</i>"]
    TEL["ps4_teleop<br/><i>buttons → commands</i>"]
    VC["vehicle_control<br/><i>modes · limits · odometry</i>"]
    WD["wheel_driver<br/><i>all CAN work</i>"]
  end

  subgraph BUS["&nbsp;&nbsp;CAN can0 · 500 kbit/s · PEAK USB adapter&nbsp;&nbsp;"]
    direction LR
    SEV["4 Sevcon<br/>wheel drives"]
    STEER["4 LINAK<br/>steering"]
    LIFT["4 LINAK<br/>lift"]
  end

  PS4 --> JOY
  JOY -- "/joy" --> TEL
  TEL -- "/nexus/cmd_vel" --> VC
  TERM -. "/nexus/cmd_vel" .-> VC
  TEL -- "/nexus/lift/command_mm" --> WD
  TEL -. "enable · disable · stop_all" .-> WD
  TEL -. "set_mode_*" .-> VC
  VC -- "4 wheel speeds + 4 angles<br/>/nexus/fr_v ... /nexus/br_r" --> WD
  WD -- "feedback, motion_allowed" --> VC
  WD --- SEV & STEER & LIFT

  classDef you fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  class PS4,TERM you
  class JOY,TEL,VC,WD sw
  class SEV,STEER,LIFT hw
```

Three ROS 2 nodes in two packages. Each node is a thin rclpy wrapper around plain Python logic without ROS imports,
so the logic can be tested without ROS (section 16). The nodes only talk through topics and services, so each one can
be started, tested or replaced alone (for example `vehicle_control:=false` to send wheel commands by hand).

| Node | Package | Job | Logic in |
|---|---|---|---|
| `wheel_driver` | linak_steering | all CAN work: start every device, enable / disable the drives, send speed, steering and lift commands every 50 ms, watch for faults | `driver/wheel_driver.py` |
| `vehicle_control` | linak_steering | one drive command (forward speed + turn rate) -> 4 wheel speeds + 4 steering angles in one of three modes; limits; odometry | `vehicle/controller.py`, `vehicle/kinematics.py` |
| `ps4_teleop` | ps4_teleop | controller buttons -> drive commands, lift targets, service calls | `ps4_teleop/ps4_teleop/teleop_logic.py` |

### 2.2 Driver states

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 50, "rankSpacing": 55, "curve": "basis"}}}%%
flowchart TD
  OFF(["OFF"])
  ST["STARTING<br/><i>log in, make safe, start every device</i>"]
  RD["READY<br/><i>drives off, brakes on: nothing moves</i>"]
  EN["ENABLING<br/><i>capacitor check, brake release, switch on</i>"]
  ON(["ENABLED<br/><i>wheels, steering, lift follow commands</i>"])
  DIS["DISABLING<br/><i>wheels to 0, brakes on, drives off</i>"]

  OFF --> ST -- "start-up done<br/>(devices not ready are listed)" --> RD
  RD -- "enable (Options)" --> EN --> ON
  EN -- "error, STOP or disable:<br/>everything off again" --> RD
  ON -- "disable (Share) / STOP (Circle)" --> DIS --> RD
  ON -- "drive or steering fault:<br/>fault stop (a flag, cleared by reset_faults)" --> DIS
  DIS -- "Ctrl-C (from any state):<br/>switch-off, then" --> OFF

  classDef ok fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef step fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef neutral fill:#f1f5f9,stroke:#64748b,stroke-width:2px,color:#0f172a
  class ST,RD,EN,DIS step
  class ON ok
  class OFF neutral
```

After a fault stop, `reset_faults` and a new enable are needed (section 5).

### 2.3 One drive command, from the trigger to the wheels

```mermaid
%%{init: {"sequence": {"mirrorActors": false, "actorMargin": 40, "messageMargin": 30, "boxMargin": 12}}}%%
sequenceDiagram
  autonumber
  actor U as You
  participant T as ps4_teleop
  participant V as vehicle_control
  participant D as wheel_driver
  participant W as Sevcon drives
  participant S as LINAK steering

  rect rgba(59, 130, 246, 0.15)
    Note over U,D: Enable once
    U->>T: Options
    T->>D: /wheel_driver/enable
    D->>W: capacitor check · brake 24 V · 0x0006 → 0x0007 → 0x000F
  end

  rect rgba(34, 197, 94, 0.15)
    Note over U,S: Driving (every 50 ms)
    U->>T: R2 + left stick
    T->>V: /nexus/cmd_vel (speed, turn rate)
    V->>D: 4 wheel speeds (rad/s) + 4 angles (rad)
    D->>W: command PDO 0x200+id: control word, rpm
    D->>S: position PDOs, timed to arrive together
    W-->>D: speed, status, heartbeat
    D-->>V: feedback (odometry, alignment)
  end

  rect rgba(249, 115, 22, 0.15)
    Note over U,D: Stopping
    U->>T: release R2 (or Circle / Share)
    T->>V: speed 0 (3 times)
    Note over V,D: no command for 1 s: vehicle_control sends 0,<br/>no wheel command for 0.5 s: wheel_driver sends 0
  end
```

### 2.4 Start-up on the bus

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 30, "rankSpacing": 45, "curve": "basis"}}}%%
flowchart LR
  A["listen 0.3 s<br/><i>another driver<br/>on the bus?</i>"] --> B["start SYNC 0x080<br/>+ PC heartbeat 0x745<br/><i>(heartbeat only with LINAKs<br/>or the watchdog on)</i>"]
  B --> C["all 4 drives at once<br/><i>login · make safe</i>"]
  C --> D["drive by drive<br/><i>heartbeat · NMT Start · mode 3 ·<br/>PDO checks · 0x6083 = 500</i>"]
  D --> E["LINAK by LINAK<br/><i>NMT Start · heartbeat watch ·<br/>CLEAR ERROR + STOP</i>"]
  E --> F(["READY"])

  classDef step fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef ok fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  class A,B,C,D,E step
  class F ok
```

---

## 3. Packages and files

### linak_steering (ament_python, version 0.3.0)
| File | Lines | What it does |
|---|---|---|
| `linak_steering/`: `package.xml`, `setup.py`, `setup.cfg`, `resource/linak_steering` | | ROS 2 package description. Dependencies: rclpy, std_msgs, std_srvs, geometry_msgs, nav_msgs, launch, launch_ros, python3-can. Installs two programs: `wheel_driver`, `vehicle_control` |
| `linak_steering/config/wheel_system.yaml` | 51 | the settings both nodes read (section `/**` for both, then one section per node). Holds the Sevcon login value |
| `linak_steering/launch/wheel_system.launch.py` | 68 | starts wheel_driver + vehicle_control with the config; arguments `wheels`, `steering`, `lift`, `can_channel`, `vehicle_control`, `config`. The arguments are written to a second parameter file that is given after the config, so they override it (fixed 2026-10-13: before, the config silently won). The whole launch stops when wheel_driver stops; wheel_driver gets 30 s to switch off before SIGTERM |
| `linak_steering/linak_steering/driver_node.py` | 167 | ROS 2 node `wheel_driver`: parameters, `DriverConfig`, topics and services, feedback at 20 Hz, status at 2 Hz. Handles SIGINT/SIGTERM itself so the switch-off runs with working logging |
| `linak_steering/linak_steering/vehicle_control_node.py` | 174 | ROS 2 node `vehicle_control`: parameters, topics, the 20 Hz step, odometry message; speed 0 to every wheel on exit |
| `linak_steering/linak_steering/driver/config.py` | 94 | fixed hardware facts (node IDs, directions, gear, polarity, strokes, heartbeat node 69) and `DriverConfig` with `validate()` |
| `linak_steering/linak_steering/driver/can_bus.py` | 191 | `CanInterface`: opens the python-can bus (checks first that the SocketCAN interface exists and is up), one receive thread with handlers per CAN ID, a locked `send()` that never raises, kernel-timed periodic frames (SYNC), error-frame decoding, error hints (interface down / removed / buffer full) |
| `linak_steering/linak_steering/driver/canopen.py` | 224 | CANopen helpers: COB-IDs, NMT Start, SDO encoding (expedited), abort-code meanings, CiA 402 state from the status word, EMCY and error-frame decoding |
| `linak_steering/linak_steering/driver/sdo_client.py` | 102 | `SdoClient`: one per device; one request at a time per device (devices in parallel); 1 s timeout x 3 tries; abort -> `SdoAbortError` with the meaning |
| `linak_steering/linak_steering/driver/sevcon_drive.py` | 731 | `SevconDrive`: one Sevcon Gen4 drive: start, enable steps, disable, fault reset, fault list, receive handlers, the command PDO, SDO speed fallback |
| `linak_steering/linak_steering/driver/linak_actuator.py` | 232 | `LinakActuator`: one LINAK actuator (steering or lift): start, status decoding, error handling, the command PDO |
| `linak_steering/linak_steering/driver/wheel_driver.py` | 623 | `WheelDriver`: owns the bus, the 4 drives and 8 actuators, the threads, the job queue, the 20 Hz control loop (supervision, fault stop, command PDOs, PC heartbeat), shutdown, the status snapshot |
| `linak_steering/linak_steering/driver/conversions.py` | 140 | every formula from the old code: rad/s <-> rpm, angle <-> LINAK mm, limits, synchronised steering speeds, PDO payloads |
| `linak_steering/linak_steering/driver/sevcon_faults.py` | 288 | the 244 Sevcon fault IDs with names and log levels (from the old `sevcon_interpret_emcy_code.cpp`) |
| `linak_steering/linak_steering/vehicle/kinematics.py` | 176 | `Geometry`, rigid-body wheel commands, the three modes, turning limits, odometry fit |
| `linak_steering/linak_steering/vehicle/controller.py` | 386 | `VehicleController`: command timeout, ramps, limits, stroke check, mode changes, speed scaling, alignment gate, odometry, status |

### ps4_teleop (ament_python, version 0.3.0)
| File | Lines | What it does |
|---|---|---|
| `ps4_teleop/`: `package.xml`, `setup.py`, `setup.cfg`, `resource/ps4_teleop` | | dependencies incl. `joy` and `linak_steering`; installs `ps4_teleop` |
| `ps4_teleop/config/ps4_teleop.yaml` | 41 | button/axis numbers, speed limit steps, curvature, spin rate, lift step, dead zones, timeout; joy_node settings |
| `ps4_teleop/launch/ps4_teleop.launch.py` | 50 | joy_node (`SDL_JOYSTICK_HIDAPI=0` for Linux button numbering) + ps4_teleop + (unless `with_driver:=false`) the wheel system. Stops when ps4_teleop stops |
| `ps4_teleop/ps4_teleop/teleop_logic.py` | 258 | all decisions, no ROS: buttons -> requests, triggers -> speed, stick -> curvature, D-pad -> lift target, arming, controller-lost handling |
| `ps4_teleop/ps4_teleop/teleop_node.py` | 166 | ROS 2 node: reads `/joy` (or the device reader), runs the logic at 20 Hz, publishes, calls services asynchronously |
| `ps4_teleop/ps4_teleop/js_reader.py` | 142 | fallback without the joy package (`input_source:=device`): reads `/dev/input/js0` directly |

---

## 4. Threads and timing (wheel_driver)

Nothing in the ROS executor ever waits for the bus.

| Thread | Rate | Does |
|---|---|---|
| ROS executor (rclpy) | callbacks | topic setters (store values), service requests (queue a job, return at once), publishing |
| `can_rx` | every frame | receives every frame and calls the handlers of its CAN ID: heartbeats, EMCY, status/speed PDOs, LINAK status, SDO replies |
| `sequencer` | one job at a time | jobs that wait for SDO replies: start-up, enable, disable, fault switch-off (urgent), reset faults, secure a drive, restart a rebooted device |
| `control` | 50 ms | supervision (heartbeat ages, LINAK silence), fault stop decision, secure checks, command PDOs; then the PC heartbeat 0x745, **only after a complete cycle** |
| `sdo_fr` ... `sdo_br` | 50 ms each | per drive: SDO speed writes (drives without a verified command PDO) and SDO reads when PDOs are missing |
| SYNC 0x080 | 50 ms | python-can `send_periodic` (the kernel's broadcast manager); it dies with the process |

Each `SdoClient` has one lock, held for its whole request and reply (up to 3 x 1 s): it only blocks that one
device. `CanInterface` has a send lock. The order is always SdoClient -> send lock, so there is no deadlock path.

| Timeout | Value |
|---|---|
| SDO | 1 s x 3 |
| drive heartbeat | 2 s |
| LINAK status | 1 s |
| wheel command | 0.5 s |
| steering target | 1 s |
| feedback published only if younger than | 0.75 s |
| vehicle command | 1 s |
| controller data | 0.5 s |

---

## 5. States

| What | States | Notes |
|---|---|---|
| Driver (`WheelDriver.state`) | OFF -> STARTING -> READY <-> ENABLING -> ENABLED -> DISABLING -> READY; OFF at shutdown | two flags stop all motion while ENABLED: `stop_latched` (stop_all; cleared by enable) and `fault_stop` (cleared by reset_faults). `motion_allowed` = ENABLED, no flag, every drive ENABLED, every steering actuator READY |
| Sevcon drive | OFFLINE, STARTING, READY (power stage off, brake on), ENABLING, ENABLED, FAULT, RESET (boot-up frame seen: will be restarted), COMM_LOST (no heartbeat 2 s), ERROR (start-up failed) | the drive's own CiA 402 state is decoded separately from its status word (fault = bit 3) |
| LINAK actuator | OFFLINE, STARTING, READY, FAULT (error code other than 0/1, over-current, EMCY, position lost), RESET, COMM_LOST (no status 1 s), ERROR | |
| Vehicle mode change | NONE -> STOPPING (slow down until every wheel reports < 0.01 rad/s) -> ALIGNING (steer to the new mode, speed 0, until every angle is within 0.05 rad) -> NONE | with a drive left out only car mode works, because STOPPING waits for all four wheels |

---

## 6. Sequences on the bus

**Start-up** (`_job_startup`)
1. Listen 0.3 s: does anybody else send SYNC or 0x745? If yes, an error is logged (another driver is probably
   running); the start-up carries on.
2. Start SYNC (0x080, 20 Hz); the control loop starts sending 0x745 (only when LINAKs are used or the watchdog is on).
3. All four drives **at the same time**: login (0x5000/1 read; if below 4, 0x5000/2 = password; read again, must be 4);
   make safe (read the status; if still switched on: 0x60FF = 0 and wait until |speed| <= 30 rpm (max 4 s); then
   brake 0x6C11/2 = 0 (skipped while the drive is in fault); then 0x000D if it was switched on).
4. Drive by drive: 0x1017 = 500 (only if different); optional watchdog 0x1016/1; NMT Start `000#01 id`, wait for
   heartbeat 05; check 0x6061 = 3; read the stored command PDO layout -> PDO or SDO; read the status/speed PDO layouts;
   read-only diagnostics 0x5800, 0x1005, 0x5902, 0x1016/0-7; 0x6083 read, then 500 written; a fault -> fault list + one
   reset 0x0080. READY.
5. LINAK by LINAK: NMT Start; 0x1016/1 = (69 << 16) | 500; 0x1800/5 = 250; read 0x4000/1-2; CLEAR ERROR (0xFB00), 50 ms,
   STOP (0xFB03); wait (max 1.5 s) for a status with error 0. READY.

**Enable**: drives and steering actuators that lost communication or restarted (OFFLINE, ERROR, RESET, COMM_LOST)
are started again; a device in FAULT is not (the enable stops with "not ready": `reset_faults` first); then all
drives at once: precharge only if 0x6079 < 0x5821 (0x5180 = 1,
poll every 50 ms, max 5 s); drive by drive: access level check, brake 0x6C11/2 = 0x1800 (24 V, written every time);
drive by drive: 0x60FF = 0, fault reset if needed, 0x0006 -> 0x0007 -> 0x000F (each waits up to 12 s for the status
word). STOP / disable / shutdown cancel it at the next step; any error switches everything off again.

**Every 50 ms while enabled**: each drive gets its command PDO `0x200+id` (control word 0x000F, target speed in rpm,
max torque 1000), or an SDO 0x60FF write if its layout was not verified; steering targets go to all four steering
actuators together, with speed bytes chosen so they arrive together, only if all four targets are fresh; the lift
target goes to all four lift actuators.

**Disable / switch-off** (`_switch_off`): 0x60FF = 0 by SDO to every reachable drive -> wait until every drive reports
< 0.02 rad/s (max 5 s) -> brake 0x6C11/2 = 0 on all drives at once -> 0x000D on all drives at once -> LINAK STOP. Drives
that do not confirm are reported (`NOT CONFIRMED OFF`).

**Fault stop**: decided in the control loop the moment a drive or steering actuator is not OK while enabled: speed 0 in
the same cycle, fault list read, urgent switch-off. `reset_faults`: switch-off, 0x0080 on faulted drives, brake written
again, LINAK CLEAR/STOP, restart what lost communication. Some Sevcon faults (PowerFrame, encoder) clear only with a
power cycle.

**Device reboot** (boot-up frame `70x#00`): the device is marked RESET and restarted automatically (a Sevcon loses its
login on reboot). While enabled this is also a fault stop.

**Secure** (READY only, at most every 2 s per drive): a drive whose brake output or power stage is still on gets brake 0
and 0x000D.

**Shutdown** (Ctrl-C / SIGTERM): cancel jobs, wait up to 15 s for a running one, switch-off as above, stop the threads
(heartbeat stops), close the bus (SYNC stops).

---

## 7. CAN frames, objects and faults

| COB-ID | Direction | Content |
|---|---|---|
| `0x000` | PC -> device | NMT Start one node: `01 id` (never broadcast) |
| `0x080` | PC | SYNC, 8 zero bytes, 20 Hz |
| `0x080+id` | device | EMCY. Sevcon: fault ID in bytes 3-4 (little-endian) |
| `0x180+id` (5-12) | LINAK | status: position U16 0.1 mm (bytes 0-1), current (2), status flags (3), error code (4) |
| `0x200+id` (1-4) | PC -> Sevcon | command: control word U16 (0-1), target speed I32 rpm (2-5), max torque U16 = 1000 (6-7) |
| `0x200+id` (5-12) | PC -> LINAK | command: position U16 0.1 mm (or 0xFB00 clear error, 0xFB03 stop), current 0xFB, speed byte, soft start 0xFB, soft stop 0xFB, 0, 0 |
| `0x280+id` | Sevcon | status word in bytes 6-7 |
| `0x480+id` | Sevcon | actual speed I32 rpm in bytes 4-7 |
| `0x580+id` / `0x600+id` | | SDO reply / request (expedited) |
| `0x700+id` | device | heartbeat: `00` boot-up, `05` operational, `7F` pre-operational. Only the Sevcons send it all the time; the LINAKs send one `00` at power-on |
| `0x745` | PC | PC heartbeat (node 69), data `05`, 20 Hz (sent when LINAKs are used or the watchdog is on) |

**Sevcon objects used**: 0x5000/1-2 access level / password, 0x1017 producer heartbeat, 0x1016 consumer heartbeat (read;
written only with the watchdog), 0x6040 control word, 0x6041 status word, 0x6061 mode display, 0x606C actual speed,
0x60FF target speed, 0x6083 max acceleration, 0x5180 precharge, 0x6079 capacitor voltage, 0x5821 minimum precharge
voltage, 0x6C11/2 brake output, 0x5300 fault list, and the PDO layouts (read only). **Never written**: 0x6060 mode, PDO
layouts, 0x5902, 0x1005. LINAK objects: 0x1016/1, 0x1800/5 (written), 0x4000/1-2 (read).

**CiA 402 status word**: 0x0450 switch on disabled, 0x0431 ready to switch on, 0x0433 switched on, 0x0437 operation
enabled; bit 3 = fault (e.g. 0x0418, 0x0818); bit 11 = internal limit active (0x0837).

**Faults seen on our drives** (names from `driver/sevcon_faults.py`):

| ID | Name | When seen |
|---|---|---|
| 0x4F01 | Unexpected slave state | at every NMT start (normal) |
| 0x4681 | Unit in pre-operational | NMT Start missing (normal before the start) |
| 0x54C2 | PowerFrame Fault | front-right at power-up (2026-10-13) |
| 0x54C3 / 0x54C5 / 0x54C7 | PowerFrame s/c M1 / M2 / M3 upper | front-right (2026-10-13); cleared only by a power cycle |
| 0x46C3 | Fault Ride Through | front-right (2026-10-13) |
| 0x52C1 | Encoder Fault | back-right before its motor was replaced (2026-10-13) |
| 0x52C3 | Current Control Fault | back-right; and a drive enabled with its motor disconnected |
| 0x45C3 / 0x4DC3 | Low Battery cutout / Power Supply Critical | when the robot is switched off (normal) |

LINAK (texts from `driver/linak_actuator.py`): error code 1 = needs a STOP command (normal at start-up); 5 = failed to
keep the heartbeat (seen 2026-10-13, cleared only by a power cycle); 8 = PC heartbeat 0x745 missing or late; EMCY 0x3221 from all LINAKs when the robot is switched off.

---

## 8. Formulas (`driver/conversions.py`, all from the old code)

| Quantity | Formula | Example |
|---|---|---|
| wheel speed -> drive target | rpm = round(direction x rad/s x 144 / 0.104719755) = direction x 1375.10 x rad/s | 0.05 rad/s on fr (direction -1) -> -69 rpm |
| drive speed -> wheel speed | rad/s = direction x rpm x 0.104719755 / 144 | |
| wheel speed -> ground speed | m/s = rad/s x 0.395 | 1.5 rad/s = 0.59 m/s |
| steering angle -> stroke | mm = polarity x 3.3237 x degrees(angle - offset) + 66.055 | 0 rad on fr (offset -0.03) -> 71.8 mm |
| stroke -> steering angle | angle = polarity x radians(0.3009 x mm - 19.874) + offset | |
| stroke limits | 0-300 mm = -19.87 deg ... +70.4 deg (polarity +1), -70.4 ... +19.87 deg (polarity -1), plus offset | |
| LINAK code | code = round(mm x 10); valid 0 ... 0xFAFF; 0xFB00 and up are commands; 0xFE00 in feedback = position lost | 250 mm -> 2500 |
| steering speeds | the actuator with the largest move gets speed byte 200, the others 200 x their move / largest move (min 20) | all four arrive together |
| brake output | 24 V x 256 = 0x1800 (unit 1/256 V) | |
| capacitor | 0x6079 and 0x5821 in 1/16 V | 0xA0 = 10 V |

---

## 9. Vehicle control (`vehicle/`)

- **Geometry**: x forward, y left, origin in the middle of the four wheels. Wheels at fl (+ox, +oy), fr (+ox, -oy),
  bl (-ox, +oy), br (-ox, -oy), ox = 1.32899 m, oy = 1.14138 - 0.036688 x 3 = 1.03132 m.
- **Rigid body**: for a body motion (vx, vy, w) every wheel moves with (vx - w y_i, vy + w x_i); its steering angle is
  the direction, its speed the length (angles kept within +-90 deg by flipping the speed sign). In a curve every wheel
  gets its own speed.

| Mode | Wheels | Limit |
|---|---|---|
| `car` | front wheels steer, rear wheels straight (turning centre on the rear-axle line) | inner front wheel at most 0.33 rad: smallest radius 8.79 m |
| `four_wheel` | front and rear steer opposite ways (centre on the y axis) | radius at least 5.5 m |
| `on_the_spot` | wheels at +-52.19 deg, the robot turns around its centre | wheel speed = w x 1.682 m |

- **Speed and curve** (car / four_wheel): the command (vx, w) becomes speed vx and curvature k = w / vx. vx follows the
  command at 0.15 m/s²; k follows only as fast as the steering may turn (0.35 rad/s per wheel), inside the mode limit,
  the 0.2 rad/s yaw limit and every actuator's stroke. **The curve only changes while moving**: the stick does nothing
  while standing. When the command is 0 or reverses, k is kept: the robot stops along its curve.
- **Limits**: 0.5 m/s, 0.2 rad/s; all four wheel speeds scaled together so none exceeds 1.5 rad/s.
- **Alignment gate**: if a measured steering angle lags its command by more than 0.05 rad, the wheel speeds are scaled
  down (to 0 at 0.15 rad).
- **Odometry**: least-squares rigid-body fit of the measured wheel velocity vectors (at least 3 fresh wheels),
  published as `/nexus/odom` (odom -> base_footprint, no TF).
- No command for 1 s -> 0. While `motion_allowed` is false the outputs are held at 0.

---

## 10. PS4 teleop (`ps4_teleop/ps4_teleop/teleop_logic.py`)

| Control | Action |
|---|---|
| **Options** | enable (drives on, brakes released) |
| **R2** | drive forward, proportional, up to the speed limit |
| **L2** | with R2: speed 0 ("brake"). Alone (after being released): reverse at up to half the limit |
| **Left stick** | steer while moving (turn rate = speed x stick x 0.18 1/m); in on-the-spot mode: spin direction (with R2) |
| **R1 / L1** | speed limit +- 0.05 m/s (starts at 0.1, range 0.05-0.5) |
| **Triangle / Square / Cross** | car / four_wheel / on_the_spot mode |
| **D-pad up / down** | hold to raise / lower the lift (target 15 mm beyond the current height, 120-350 mm) |
| **Share** | disable |
| **Circle** | STOP (stop_all + disable); wins if pressed with Options |

Every 50 ms: is the controller data fresh (< 0.5 s)? If not: speed 0, lift hold, disable (Options needed after
reconnecting). Buttons act on a press, remembered between steps so a quick tap is never lost; buttons held while
connecting are ignored. Triggers count only after being seen below 5 % ("armed"): after start, reconnect, Options,
Share, Circle. Outputs: Twist while moving, 3 zeros after release, then silence. Button numbers (Linux `hid-playstation`
via joy_node): Cross 0, Circle 1, Triangle 2, Square 3, L1 4, R1 5, Share 8, Options 9; axes 0 left stick X, 2 L2,
5 R2, 7 D-pad up/down; confirmed by USB (2026-10-12) and Bluetooth (2026-10-13).

---

## 11. Topics, services and settings

| Name | Type | Direction | Meaning |
|---|---|---|---|
| `/nexus/cmd_vel` | geometry_msgs/Twist | into vehicle_control | linear.x m/s (+ forward), angular.z rad/s (+ left) |
| `/nexus/<w>_v/command`, `/nexus/<w>_r/command` | std_msgs/Float64 | into wheel_driver | wheel speed rad/s (+ forward); steering angle rad (+ = turned left); w = fr, fl, bl, br |
| `/nexus/<w>_v/feedback`, `/nexus/<w>_r/feedback` | std_msgs/Float64 | from wheel_driver | measured speed / angle (only while under 0.75 s old) |
| `/nexus/lift/command_mm` | std_msgs/Float32 | into wheel_driver | one height target for all four lift actuators, 120-350 mm |
| `/nexus/lift/feedback_mm` | std_msgs/Float32MultiArray | from wheel_driver | lift positions fr, fl, bl, br |
| `/nexus/odom` | nav_msgs/Odometry | from vehicle_control | wheel odometry (no TF broadcast) |
| `/wheel_driver/status` | std_msgs/String (JSON, 2 Hz) | from wheel_driver | state, fault reason, every device, CAN counters |
| `/wheel_driver/motion_allowed` | std_msgs/Bool | from wheel_driver | true only while enabled and not stopped |
| `/vehicle_control/mode`, `/vehicle_control/status` | std_msgs/String | from vehicle_control | mode; mode change progress and outputs (JSON) |

Services (std_srvs/Trigger): `/wheel_driver/enable`, `/wheel_driver/disable`, `/wheel_driver/stop_all` (latched until
enable), `/wheel_driver/reset_faults`; `/vehicle_control/set_mode_car`, `/vehicle_control/set_mode_four_wheel`,
`/vehicle_control/set_mode_on_the_spot`.

**Settings** (`linak_steering/config/wheel_system.yaml`):

| Setting | Default | Meaning |
|---|---|---|
| `steering_offsets_rad` | [-0.03, 0.0, 0.02, 0.02] | steering zero offsets fr, fl, bl, br (V3-6 values), both nodes |
| `max_wheel_speed_rad_s` | 1.5 | hard limit per wheel (0.59 m/s), both nodes |
| `can_channel`, `can_interface` | can0, socketcan | CAN interface |
| `sevcon_password` | see `SEVCON_LOGIN.md` | Sevcon login (0x5000/2); only in this file, never in the code |
| `speed_method` | auto | auto: PDO if the drive's stored command PDO matches, else SDO; or force pdo / sdo |
| `wheels`, `steering` | all | which drives / steering actuators to use: all, none, or e.g. `fr,bl` |
| `lift_enabled`, `lift_min_mm` | true, 120.0 | lift on/off, lowest target |
| `sevcon_watchdog_ms` | 0 | 0 = off; e.g. 500 = drives stop by themselves 0.5 s after the PC heartbeat stops |
| `wheel_radius`, `wheel_increments` | 0.395, 3 | V3-6 values |
| `default_mode` | car | mode at start |
| `max_linear_speed`, `max_yaw_rate` | 0.5, 0.2 | m/s, rad/s |
| `max_linear_accel`, `max_yaw_accel`, `max_steering_rate` | 0.15, 0.2, 0.35 | m/s², rad/s², rad/s |

`ps4_teleop/config/ps4_teleop.yaml`: button/axis numbers, `speed_start` 0.1, `speed_step` 0.05, `speed_max` 0.5,
`max_curvature` 0.18, `max_spin_rate` 0.2, `lift_step_mm` 15.0, dead zones, `input_timeout_s` 0.5.

**Number types matter**: whole numbers for `wheel_increments`, `sevcon_watchdog_ms`, `sevcon_password` and the
button/axis numbers; every other number with a decimal point (`0.0`, not `0`), otherwise the node stops with
`expecting type ...`. ROS 2 rule used by the launch file: a node-specific entry beats `/**`, and of two node-specific
entries the later file wins.

---

## 12. Robot values and where they come from

All values come from the original ROS 1 code of robot V3-6 (`robot_bcs/src/...` in the original-system repository) or
from the robot's settings file, and are constants in `driver/config.py`, `vehicle/kinematics.py`, `driver/conversions.py`,
`driver/sevcon_drive.py`, `driver/linak_actuator.py`, `driver/wheel_driver.py`, or settings.

| Value | Meaning | ROS 1 source |
|---|---|---|
| 1.32898775148 m | half wheelbase | `nexus_base_controller/launch/base_controller.launch:21` |
| 1.14138470412 m, 0.036688 m, 3 increments | half track at 90 in, reduction per increment, this robot's setting | `base_controller.launch:9-10`; `robot-config.txt` |
| 0.395 m | wheel radius (robot-config `WHEELRADIUS`; launch default 0.385, code default 0.404) | `robot-config.txt` |
| 144 | gear ratio motor : wheel | `nexus_can/application/launch/v3/drive.launch:64-69` |
| fr -1, fl +1, bl +1, br -1 | motor direction | `drive.launch:71-75` |
| 3.3237 mm/deg, 66.055 mm; 0.3009 deg/mm, -19.874 deg | steering angle <-> stroke | `profile_position_linak.cpp:142, 218, 220` |
| 300 / 350 mm | steering / lift stroke | `drive.launch:129-138` |
| 120 mm | lowest lift target | `nexus_launch/launch/v3-6/bcs-v3-6.launch:3` |
| fr -0.03, fl 0, bl +0.02, br +0.02 rad | steering zero offsets | `bcs-v3-6.launch:4-7` |
| 0.33 rad; 5.5 m | car-mode inner wheel limit; four-wheel smallest radius | `base_controller_inphase.cpp:196-197`, `base_controller_outphase.cpp:12` |
| 500 ms; 500; 1000; 0x1800 | drive heartbeat; max acceleration 0x6083; max torque; 24 V brake output | `sevcon_node.cpp:40, 63-67, 81-85` |
| 12 s; 5 s | wait per CiA 402 step; precharge limit | `status_word_handler.cpp:127`, `sevcon_driver.cpp:60-94` |
| 0x745, data 05 | PC heartbeat for the LINAKs (old 40 Hz, now 20 Hz) | `linak_driver.cpp:105-117` |
| 2500 rpm | safety cap per drive (about 0.72 m/s) | the first driver (V1) |

Derived: track 2.063 m · wheelbase 2.658 m · on-the-spot angle 52.19 deg · car-mode smallest radius 8.79 m · 1 wheel
rad/s = 1375.1 motor rpm = 0.395 m/s · 0x6083 = 500 -> about 3.5 s to stop from 0.5 m/s.

**Still to measure on the robot**: the real wheel radius (0.385 / 0.395 / 0.404 m in the old code; drive 2.00 m and
compare `/nexus/odom`), the steering offsets and `wheel_increments` of our unit.

---

## 13. Safety design

| Behaviour | Where |
|---|---|
| nothing moves until enabled; steering and lift only while enabled | `WheelDriver.motion_allowed`, `control_step` |
| brake written on every enable, never remembered | `SevconDrive.release_brake` |
| everything stops on any drive or steering problem (fault stop) | `control_step` |
| drives left on by a crashed run are stopped at start, all at once | `SevconDrive.prepare/make_safe`, `_job_startup` |
| drives found on while not enabled are switched off | `control_step` + `_job_secure` |
| the PC heartbeat stops if the driver crashes, hangs or keeps failing (the LINAKs then stop after 0.5 s) | `_control_loop` |
| a device that does not confirm "off" is reported | `_switch_off` |
| STOP / disable cancel a running enable; enable refused during a disable | `_enable_cancelled`, `request_enable` |
| clear refusal to start without `can0` | `can_bus.check_socketcan_up` |
| teleop: triggers armed, quick taps kept, a lost controller disables | `teleop_logic.py` |
| optional drive watchdog (`sevcon_watchdog_ms`) | `SevconDrive.set_watchdog` |
| **not in this software**: power switching, PLC, E-stop | the robot's power and E-stop circuit |

What happens when something fails:

| Event | Result |
|---|---|
| release R2 | slows at 0.15 m/s² (about 0.7 s from 0.1 m/s, 3.5 s from 0.5 m/s) |
| Circle (STOP) | speed 0 at once, the drives slow on their own ramp, then brakes on, drives off |
| drive / steering fault | fault stop: everything 0, brakes on, drives off, until `reset_faults` + enable |
| controller data missing 0.5 s | speed 0, lift hold, disable |
| driver crash or hang | heartbeat 0x745 stops: the LINAKs stop after 0.5 s; **the wheel drives keep their last speed** unless `sevcon_watchdog_ms` is set |
| CAN interface lost | fault stop within about 1 s with steering actuators in use (LINAK silence 1 s), else 2 s (drive heartbeat); nothing reaches the drives any more: they keep their last speed |

---

## 14. Design decisions (summary)

| # | Decision |
|---|---|
| D1 | Ubuntu 26.04 + ROS 2 Lyrical everywhere |
| D2 | logic in plain Python modules, thin rclpy wrappers |
| D3, D9, D21 | PS4 through joy_node with `SDL_JOYSTICK_HIDAPI=0`, `/dev/input/js0` fallback; no dead-man button |
| D6 | command PDOs every 50 ms; exit: wheels 0, brakes on, 0x000D, LINAK STOP, SYNC and heartbeat off |
| D10, D23 | the drives' stored PDO layouts are only read: matching -> PDO, different -> SDO |
| D11 | drive-behaviour values from the old system (12 s per CiA 402 step, 5 s precharge) |
| D13 | the packages hold only what runs on the robot; tests and the simulator are separate (`tests/`) |
| D14 | no PLC code and no E-stop logic: power is switched outside the driver |
| D15 | car / four_wheel as speed + curvature; the curve changes only while moving |
| D16 | PC heartbeat only after a complete control cycle; optional drive watchdog, off by default |
| D17 | fault stop on any drive or steering problem, until `reset_faults` + enable |
| D20 | start-up order decided 2026-10-12 (section 6) |
| D22 | make-safe on all drives at once at start |
| D24 | the driver does not bring `can0` up; it refuses to start with a clear message if `can0` is missing or down |

Fixes from five audit rounds (keep them when changing the code): brake re-sent on every enable; login on all drives
and after reboots; PC heartbeat 0x745 instead of 0x701; NMT Start per node; fault detection by status bit 3 + EMCY +
fault list; separate threads; make-safe at start; NMT state supervision; watchdog read-back; stale feedback not
published; teleop arming and quick taps; one rclpy log call line per level; clear message for wrong parameter types;
launch arguments override the config (2026-10-13).

---

## 15. Changing things

- **A setting** (offsets, radius, limits, speeds, button numbers): the YAML files; restart the launch.
- **A fixed robot value** (node IDs, gear, directions, strokes): `driver/config.py`; geometry: `vehicle/kinematics.py`
  `Geometry`; timings: the constants at the top of `sevcon_drive.py`, `linak_actuator.py`, `wheel_driver.py`,
  `vehicle/controller.py`. Keep the comment that names the old source.
- **A new behaviour**: in the plain-Python modules, not in the node wrappers. rclpy rule: one logger call line per log
  level (a single call line used with two levels crashes with "Logger severity cannot be changed between calls").
- **After any change**: run the offline tests (section 16), then the real configuration on a virtual `can0`, then the
  robot.

## 16. Offline tests (`tests/`)

| Test | What it checks | Result 2026-10-12 (same on 2026-12-01) |
|---|---|---|
| `wheel_bus_sim.py` | a CAN bus simulator with 4 Sevcons and 8 LINAKs (options: fault injection, main power off, no lift); refuses any SocketCAN interface that is not `vcan` | used by the tests |
| `python3 -m pytest -q tests` | 109 unit and system tests: conversions, CANopen, drives, actuators, the driver against the simulator, vehicle control, teleop | 109 passed |
| `python3 chain_test.py` | the three real nodes (with a small rclpy stand-in) from a simulated PS4 to the simulated bus | CHAIN_OK |
| `bash ros2_system_test/run_ros2_test.sh` | the real ROS 2 launch against the simulator (needs `python3-msgpack`) | ALL PASSED |

## 17. Glossary

| Term | Meaning |
|---|---|
| CAN, SocketCAN, `can0` | the bus the drives and actuators share; Linux shows the USB adapter as a network port |
| CANopen node | a device on the bus with a number (1-127) |
| NMT | network management: start / stop / reset a node |
| SDO | read or write one setting of a device; used at start-up and for checks |
| PDO | fast cyclic data: speed or position commands and feedback |
| SYNC | timing pulse that tells devices when to send and apply PDOs |
| EMCY | a device's emergency (fault) message |
| heartbeat | "I am alive" message, `0x700 + node`; the PC's own is `0x745` |
| CiA 402 | the standard drive state machine (switch on, enable operation, fault reset) |
| enable / disable | switch the drives on (brakes released) / off (brakes on) |
| fault stop | everything stops and the drives switch off after a drive or steering fault |
| Sevcon Gen4 | the wheel motor drives (supplier Heinzmann) |
| LINAK | the electric linear actuators for steering and lift |
| PEAK PCAN-USB | the USB-to-CAN adapter |
| car / four_wheel / on_the_spot | the three drive modes (section 9) |
| odometry | the robot's movement estimated from the wheels |
