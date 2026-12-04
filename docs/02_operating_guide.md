# Operating guide: run the ROS 2 wheel driver and drive the robot with a PS4 controller

**Flags used on every step**

| Flag | Meaning |
|---|---|
| ✅ **Tested** | done on robot V3-6 (date given) and it worked |
| ⚠️ **Not tested yet** | not done on the robot yet (some are tested offline); watch the result the first time |

---

## At a glance

### How everything is connected

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 60, "curve": "basis"}}}%%
flowchart LR
  subgraph LAP["&nbsp;&nbsp;Your laptop · Ubuntu 26.04 · ROS 2 Lyrical&nbsp;&nbsp;"]
    direction TB
    T["Terminals<br/><i>T1 CAN + recording · T2 driver · T3 controller / commands</i>"]
    DRV["wheel_driver + vehicle_control<br/>+ ps4_teleop"]
  end
  JS["🎮 PS4 controller<br/><i>USB or Bluetooth</i>"]
  PEAK["PEAK PCAN-USB<br/><i>can0 · 500 kbit/s</i>"]
  subgraph ROB["&nbsp;&nbsp;Robot V3-6 · wheel CAN bus&nbsp;&nbsp;"]
    direction TB
    SEV["4 Sevcon wheel drives<br/><i>nodes 1-4</i>"]
    LIN["4 steering + 4 lift LINAKs<br/><i>nodes 5-12</i>"]
  end
  JS --> DRV
  DRV -- "USB" --> PEAK
  PEAK -- "CAN cable" --> SEV
  PEAK -- "CAN cable" --> LIN

  classDef you fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  class T,JS you
  class DRV sw
  class PEAK,SEV,LIN hw
```

### One session, step by step (green = tested, amber = not tested yet)

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 30, "rankSpacing": 45, "curve": "basis"}}}%%
flowchart TD
  B0(["B0 · at the robot<br/><i>wheels free · power on · CAN cable</i>"])
  S1["1 · bring up can0<br/>✅"]
  S2["2 · record the bus<br/>✅"]
  S3["3 · connect the controller<br/>✅"]
  S4["4 · start driver + controller<br/>✅"]
  S5["5 · enable and drive<br/>✅"]
  S6["6 · lift<br/>⚠️"]
  S7["7 · watch, services<br/>✅"]
  S8["8 · drive without the controller<br/>⚠️"]
  S9["9 · one device at a time<br/>✅"]
  S10["10 · shut down<br/>✅"]
  K(["power off"])

  B0 --> S1 --> S2 --> S3 --> S4 --> S5
  S5 -. "optional" .-> S6
  S5 -. "optional" .-> S7
  S4 -. "instead of the controller" .-> S8
  S4 -. "for checks" .-> S9
  S5 --> S10 --> K

  classDef ok fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef todo fill:#fef3c7,stroke:#d97706,stroke-width:2px,color:#0f172a
  classDef neutral fill:#f1f5f9,stroke:#64748b,stroke-width:2px,color:#0f172a
  class S1,S2,S3,S4,S5,S7,S9,S10 ok
  class S6,S8 todo
  class B0,K neutral
```

### Status of every step

| Step | What | Status |
|---|---|---|
| A0 | what you need; get this repository | ✅ requirements as on the test laptop; ⚠️ `git clone` lines not tested |
| A1 | software (apt) | ✅ tested 2026-10-12 |
| A2 | fresh Ubuntu: ROS 2 Lyrical | ✅ tested 2026-10-11 |
| A3 | build the workspace | ✅ tested |
| A4 | PS4 by USB / pairing by Bluetooth | ✅ USB 2026-10-12, Bluetooth 2026-10-13 |
| A5 | check the buttons reach ROS 2 | ✅ tested (all buttons, USB and Bluetooth) |
| B0 | at the robot | checklist |
| 1 | bring up `can0` | ✅ tested |
| 2 | record the bus | ✅ tested |
| 3 | connect the controller | ✅ tested (Bluetooth on the robot) |
| 4 | start the driver (T2) and the controller (T3) | ✅ tested 2026-10-13 (3 wheels) and 2026-11-04 (4 wheels); the one-command form 4b: ⚠️ tested offline only |
| 5 | enable and drive: R2, L2, stick, speed limit, all three modes | ✅ tested 2026-11-04 on the ground, up to 0.5 m/s, no fault |
| 6 | lift with the D-pad | ⚠️ not tested |
| 7 | watch and call services | ✅ status, enable, disable, stop_all used; ⚠️ recovering with `reset_faults` not recorded |
| 8 | drive with `/nexus/cmd_vel` (no controller) | ⚠️ not tested on the robot (tested offline) |
| 9 | one wheel / one actuator at a time | ✅ tested 2026-10-13 and 2026-11-04 |
| 10 | shut down | ✅ tested |
| C | troubleshooting | column "Seen on the robot?" |
| D | offline tests | ✅ 2026-10-12, again 2026-12-01 (109 passed, CHAIN_OK, ROS 2 test passed) |
| E | drive watchdog test | ⚠️ not tested |

---

## 0. Read this first (safety)

- **This software never switches power** and has no PLC or E-stop code. On V3-6 the E-stop contactor is currently
  bypassed by a test jumper: **only the robot's key switch cuts power**.
- **If the driver, the laptop or the CAN adapter stops while the wheels turn, the wheel drives keep their last speed**
  (the drive watchdog is off by default, part E). The steering and lift actuators stop by themselves after 0.5 s.
- **PS4 by Bluetooth**: if the radio link drops silently, Linux keeps the last trigger values for a few seconds, so the
  robot can keep driving that long. USB is noticed at once.
- If main power is off when you enable, the switch-on fails after about 12 s, and the brakes are released during those
  seconds (the old system's order: brake, then switch-on).
- Wheels off the ground (frame on stands) for first tests after any change.

### Names used below
| Name | What it is |
|---|---|
| laptop | the laptop you work from (tested with Ubuntu 26.04, ROS 2 Lyrical) |
| `can0` | the CAN port of the PEAK adapter on the laptop, 500 kbit/s |
| workspace | the ROS 2 workspace that builds and runs the driver: `~/nexus_ws`, with this repository in `~/nexus_ws/src` |
| T1, T2, T3 | terminals: T1 CAN and recording; T2 the driver; T3 the controller or commands |
| fr, fl, bl, br | front right, front left, back left, back right |
| `~/robot_runs` | a folder for the day's recordings and logs (any folder works) |

---

## Part A. One-time set-up on the laptop

Skip Part A on a laptop that is already set up.

### A0. What you need
**Status:** ✅ tested (the test laptop had all of this)
- **Laptop:** Ubuntu 26.04 with ROS 2 Lyrical (A2), a USB port for the PEAK adapter.
- **Hardware:** PEAK PCAN-USB adapter with the robot's wheel-bus CAN cable; a PS4 (DualShock 4) controller with a
  micro-USB data cable.

<!-- A0-files -->
Get this repository into a ROS 2 workspace (⚠️ these lines not tested yet):
```bash
mkdir -p ~/nexus_ws/src && cd ~/nexus_ws/src
git clone REPOSITORY_URL    # REPOSITORY_URL: from the green Code button on GitHub
export REPO=~/nexus_ws/src/nexus-v36-ros2-driver      # set this in every new terminal
```
<!-- /A0-files -->

### A1. Software on top of ROS 2 (Ubuntu packages, nothing with pip)
**Status:** ✅ tested 2026-10-12
```bash
sudo apt update
sudo apt install -y python3-can can-utils joystick
#   python3-can  the CAN library the driver uses: required
#   can-utils    candump / cansend: record and look at the bus
#   joystick     jstest: check the controller without ROS (optional)
sudo apt install -y ros-lyrical-joy        # only with ros-lyrical-ros-base (ros-lyrical-desktop already has it)
sudo apt install -y python3-msgpack        # only for the ROS 2 test without the robot (part D)
python3 -c "import can; print(can.__version__)"     # 4.6.1 on Ubuntu 26.04
```

### A2. Fresh Ubuntu 26.04: ROS 2 Lyrical
**Status:** ✅ tested 2026-10-11. Skip what is already there; official guide if a step fails:
https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html
```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-lyrical-desktop ros-dev-tools python3-can can-utils joystick
echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc      # once
source /opt/ros/lyrical/setup.bash
sudo rosdep init          # "already initialized" is fine
rosdep update
printenv ROS_DISTRO       # lyrical
```
Conda (Anaconda / Miniconda) breaks ROS 2 and colcon when an environment is active: `conda deactivate`, and once
`conda config --set auto_activate_base false`.

### A3. Build the workspace
**Status:** ✅ tested
```bash
cd ~/nexus_ws
rosdep install --from-paths src -y --ignore-src      # "All required rosdeps installed successfully"
colcon build --symlink-install                       # "Summary: 2 packages finished"
source install/setup.bash                            # in every new terminal that runs or talks to the driver
ros2 pkg executables linak_steering                  # vehicle_control, wheel_driver
```
With `--symlink-install` a changed file (also the settings in `linak_steering/config/wheel_system.yaml` and
`ps4_teleop/config/ps4_teleop.yaml`) is used at the next launch without building again; a new file needs a new build.
Rebuild from scratch: `rm -rf build install log && colcon build --symlink-install`.

### A4. PS4 controller: USB, or pairing by Bluetooth
**Status:** ✅ USB 2026-10-12, Bluetooth 2026-10-13 (used on the robot)

Use only one connection at a time (USB **and** Bluetooth = two controllers).

**USB** (no pairing; a **data** cable, not charge-only):
```bash
bluetoothctl devices Connected
# If "Wireless Controller" is listed, disconnect it first:  bluetoothctl disconnect AA:BB:CC:DD:EE:FF
ls /dev/input/js0                      # must exist after plugging in (press PS if the light bar stays dark)
ls /dev/input/by-id/ | grep -i sony    # "usb-Sony_Interactive_Entertainment_Wireless_Controller-..."
```
**Bluetooth, first time only** (USB cable unplugged):
```bash
bluetoothctl show        # "Powered: yes" (else: bluetoothctl power on; rfkill unblock bluetooth)
bluetoothctl             # opens the console; type the lines below one by one
```
```
power on
agent on
default-agent
scan on
```
Hold **SHARE** and **PS** together for 3-5 s until the light bar double-flashes; the console prints
`[NEW] Device AA:BB:CC:DD:EE:FF Wireless Controller`. Then:
```
scan off
pair AA:BB:CC:DD:EE:FF
trust AA:BB:CC:DD:EE:FF
connect AA:BB:CC:DD:EE:FF
exit
```
Every other time: press **PS**; a trusted controller reconnects by itself (`ls /dev/input/js0`). Check the link type:
`grep -B1 "Wireless Controller" /proc/bus/input/devices | grep Bus= | head -1` (`Bus=0005` Bluetooth, `0003` USB).
Charge the controller before a Bluetooth session; a low battery makes the link drop.

### A5. Check that the buttons reach ROS 2
**Status:** ✅ tested (all buttons, USB 2026-10-12 and Bluetooth 2026-10-13)
```bash
SDL_JOYSTICK_HIDAPI=0 ros2 run joy joy_node      # T2: "Opened joystick: ... Wireless Controller"
ros2 topic echo /joy                             # T3: press buttons and move the sticks
# Expected: buttons 0 Cross, 1 Circle, 2 Triangle, 3 Square, 4 L1, 5 R1, 8 Share, 9 Options;
# axes 0 left stick (left = +1), 2 L2 and 5 R2 (+1 released, -1 fully pressed), 7 D-pad up/down (up = +1).
```
Ctrl-C in T3 and T2 afterwards (the launch starts its own joy_node).

---

## Part B. Every session, in this order

In every terminal that runs or talks to the driver:
```bash
source ~/nexus_ws/install/setup.bash
export REPO=~/nexus_ws/src/nexus-v36-ros2-driver
mkdir -p ~/robot_runs && cd ~/robot_runs
```

### B0. At the robot, before anything
**Status:** checklist
1. Robot powered on (drive logic, main power, steering and lift power).
2. Wheels off the ground for first tests after any change; area clear.
3. PEAK adapter in the laptop and on the robot's wheel CAN connector.
4. No other program on the CAN bus (no old ROS 1 stack, no other driver).

### Step 1. Bring up `can0` (T1)
**Status:** ✅ tested
```bash
lsusb | grep -i peak
# One line "... PEAK-System ... PCAN-USB". Nothing = re-plug, other port or cable.
ip -details link show can0
# Must exist and say "can" (a real adapter), not "vcan" (a test stand-in: remove it with sudo ip link delete can0).
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 500000
# Needed after every computer start and every re-plug of the adapter. The driver does not do it.
ip -details -statistics link show can0
# "state ERROR-ACTIVE" = fine. "ERROR-PASSIVE" / "BUS-OFF" = cable, termination, bitrate, or nothing powered.
timeout 3 candump can0 | head -20
# Lines with 701, 702, 703, 704 = the four drives' heartbeats (robot powered). The LINAKs send no heartbeat.
```

### Step 2. Record the bus (T1, leave it running)
**Status:** ✅ tested
```bash
candump -L can0,0:0,#FFFFFFFF > candump_$(date +%F_%H%M).log
# Every CAN frame and bus error into a file; Ctrl-C at the end (step 10). It contains the drive login frame.
# (candump -L -e is refused by candump: use this form.)
```

### Step 3. Connect the controller
**Status:** ✅ tested (Bluetooth on the robot)

USB: plug it in. Bluetooth: press **PS**. Check: `ls /dev/input/js0`.

### Step 4. Start the driver (T2) and the controller (T3)
**Status:** ✅ tested 2026-10-13 (3 wheels) and 2026-11-04 (all 4 wheels)
```bash
# T2: the wheel system (wheel_driver + vehicle_control)
ros2 launch linak_steering wheel_system.launch.py 2>&1 | tee -i driver_$(date +%F_%H%M).txt
# T3: the controller (joy_node + ps4_teleop), without a second driver
ros2 launch ps4_teleop ps4_teleop.launch.py with_driver:=false 2>&1 | tee -i ps4_$(date +%F_%H%M).txt
# "tee -i" shows the log and saves it; it keeps logging through Ctrl-C, so the switch-off is saved too.
```
The T2 log must show within a few seconds:
- for each drive `[sevcon_.. node N] STARTING -> READY: logged in, SWITCH_ON_DISABLED, speed by PDO` (or `by SDO`)
- for each actuator `[steering_.. / lift_.. node N] STARTING -> READY: at ... mm`
- `[driver] STARTING -> READY: all devices ready - press Options (or call ~/enable) to drive`

The T3 log: `[joy_node]: Opened joystick: ... Wireless Controller`. Nothing moves yet: drives off, brakes on.
`wheel_driver could not start: CAN interface can0 does not exist` (or `is down`): the launch stops; back to step 1.

Only some wheels (others left out): `wheels:=fr,fl,bl` (and `steering:=`, `lift:=false`) after
`wheel_system.launch.py`. With a drive left out only car mode works (a mode change waits for all four wheels).

**4b. One command for driver + controller** (⚠️ tested offline only):
`ros2 launch ps4_teleop ps4_teleop.launch.py 2>&1 | tee -i ps4_$(date +%F_%H%M).txt`. `wheels:=`, `steering:=`
and `lift:=` added to this line reach the wheel system too (checked 2026-12-01 with a launch-only test; ⚠️ not
used on the robot yet).

### Step 5. Enable and drive
**Status:** ✅ tested 2026-11-04 on the ground: all three modes, speed limit up to 0.5 m/s, no fault stop
1. **Options**: `[driver] ENABLING -> ENABLED: drives on, brakes released: you can drive`. The steering goes straight.
2. The speed limit starts at **0.1 m/s**; **L1** = -0.05, **R1** = +0.05 (0.05-0.5 m/s).
3. Release **R2** fully once (it counts only after being seen released), then press it gently: forward; more = faster.
   Release: the robot slows to a stop (about 0.7 s from 0.1 m/s, 3.5 s from 0.5 m/s).
4. **Left stick** steers while moving (in car mode the wheels only turn while the robot moves). **L2** alone (after
   releasing it once) reverses at up to half the limit; **L2 + R2** = speed 0.
5. Modes: **Triangle** car, **Square** four-wheel, **Cross** on the spot. Release the triggers first; the robot stops,
   the wheels steer to the new position (`mode change ... done`), then drive again. On the spot: **R2 + stick** spins.
6. **Share** = disable (wheels 0, brakes on, drives off). **Circle** = STOP (everything 0 at once, then disable).
   After Share, Circle, a fault or a lost controller: release the triggers, press **Options** again.

### Step 6. Lift
**Status:** ⚠️ not tested (check the lift range first: the driver only accepts 120-350 mm)

Enabled and standing still: hold **D-pad up** to raise, **D-pad down** to lower; release to stop. Without the
controller: `ros2 topic pub --once /nexus/lift/command_mm std_msgs/msg/Float32 "{data: 200.0}"`.

### Step 7. Watch and call services (another terminal)
**Status:** ✅ status, enable, disable, stop_all used · ⚠️ recovering with `reset_faults` not recorded on the robot
```bash
ros2 topic echo /wheel_driver/status --once        # state, every drive and actuator, last error, CAN counters
ros2 topic echo /vehicle_control/status --once     # mode, commanded speed, angles, motion_allowed
ros2 service call /wheel_driver/stop_all std_srvs/srv/Trigger       # STOP (latched until enable)
ros2 service call /wheel_driver/disable std_srvs/srv/Trigger        # = Share
ros2 service call /wheel_driver/enable std_srvs/srv/Trigger         # = Options
ros2 service call /wheel_driver/reset_faults std_srvs/srv/Trigger   # after FAULT STOP, then enable again
```
PowerFrame and encoder faults on a Sevcon clear only with a power cycle (robot off for at least 10 s).

### Step 8. Drive without the controller (instead of T3)
**Status:** ⚠️ not tested on the robot (tested offline in the chain and ROS 2 tests)
```bash
ros2 service call /wheel_driver/enable std_srvs/srv/Trigger
ros2 topic pub -r 20 /nexus/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
# 0.05 m/s forward, 20 times a second; angular.z = turn rate (+ = left). Ctrl-C: the last command is kept for 1 s,
# then the robot slows to 0 (at 0.15 m/s²: about 1.3 s in all from 0.05 m/s).
ros2 service call /wheel_driver/disable std_srvs/srv/Trigger
```

### Step 9. One wheel or one actuator at a time
**Status:** ✅ tested 2026-10-13 (each wheel alone) and 2026-11-04 (back-right check)
```bash
ros2 launch linak_steering wheel_system.launch.py wheels:=fl steering:=none lift:=false vehicle_control:=false 2>&1 | tee -i fl_$(date +%H%M).txt
ros2 service call /wheel_driver/enable std_srvs/srv/Trigger
ros2 topic pub -r 20 -t 80 /nexus/fl_v/command std_msgs/msg/Float64 "{data: 0.2}"   # 0.2 rad/s for 4 s, then stops by itself
ros2 topic echo /nexus/fl_v/feedback                                                # another terminal: measured speed
ros2 service call /wheel_driver/disable std_srvs/srv/Trigger
```
Steering of one wheel: `steering:=fr` and `ros2 topic pub -r 20 /nexus/fr_r/command std_msgs/msg/Float64 "{data: 0.1}"`.
Use `-t <count>` with `ros2 topic pub` instead of `timeout`. Only the selected devices are touched.

### Step 10. Shut down
**Status:** ✅ tested
1. **Share** (or the disable service) and wait for `[driver] DISABLING -> READY: drives off, brakes on`.
2. **Ctrl-C once** in T3, then in T2; wait for `[driver] DISABLING -> OFF: shutdown complete`. Do not just close the
   window: then the switch-off is skipped.
3. **Ctrl-C** in T1 to stop the recording.
4. Optional: `sudo ip link set can0 down`, unplug the adapter, switch the robot off.

---

## Part C. When something goes wrong

Keep the candump file, the T2 / T3 logs and `ros2 topic echo /wheel_driver/status --once`.

| Message | Meaning | What to do | Seen on the robot? |
|---|---|---|---|
| `CAN interface can0 does not exist` | no adapter / not recognised | plug it in, step 1 | no |
| `CAN interface can0 is down` / `CAN send ... is down` | interface not up | `sudo ip link set can0 up type can bitrate 500000` | ✅ yes |
| `CAN send ... was removed` | adapter unplugged | power off the drives (they keep their last speed), re-plug, step 1, restart the driver | ✅ yes |
| `no answer (drive off, wrong node ID or bus problem)` | a drive does not reply | drive logic power, cable, `ip -details -statistics link show can0` | ✅ yes |
| `login only reached access level ...` | password refused | `sevcon_password` in the settings | no |
| `mode 0x6061 = ..., expected 3` | drive not in speed mode | set it with Sevcon DVT; the driver never changes it | no |
| `heartbeat check 0x1016/n = ...` | the drive watches a heartbeat that is missing with this driver | set `sevcon_watchdog_ms`, or clear the entry with DVT | no |
| `stored command PDO is [...], not the expected layout: speed by SDO` | the drive stores another PDO layout | works (slower) | no |
| `switch-on failed ... no main power` | the drive cannot power up | main power on? fault list in the same line | ✅ yes |
| `precharge failed` | capacitors not charged in 5 s | drive power, fault list | no |
| `FAULT STOP, everything stops: ...` | a drive or steering actuator failed while enabled | fix the cause, `reset_faults`, enable | ✅ yes |
| `EMCY ...: Sevcon fault 0x.... name` | drive fault (overview section 7) | some clear only after a power cycle | ✅ yes |
| `NOT CONFIRMED OFF: ... Switch their power off` | a drive did not confirm brake on / off | switch that drive's power off | ✅ yes |
| `the drive restarted (boot-up frame)` / `actuator restarted` | brief power loss | restarted automatically; `reset_faults` + enable | ✅ yes |
| `found switched on (...)` | the previous run crashed | nothing: it was stopped and switched off | no |
| `left NMT operational` | the drive ignores speed commands | another CANopen program on the bus? `reset_faults` | no |
| `... is not fully off: brake on, switching it off` | a drive still on while not enabled | if it repeats every 2 s: check with DVT | no |
| LINAK `error code 4` / `error code 8` | actuator power off / PC heartbeat missing | actuator power; driver running? | no |
| LINAK `error code 5` | failed to keep the heartbeat | a power cycle cleared it on 2026-10-13 | ✅ yes |
| `another device already sends 0x745` / `SYNC` | a second program on the bus | stop it | no |
| `CAN error frame ... BUS OFF / no ACK` | bus problem | cable, termination, bitrate 500000 | no |
| `a disable is still running` | enable pressed during a disable | wait for READY, press Options again | no |
| `controller lost: stopping and disabling` | no controller data for 0.5 s | reconnect, press Options | no (tested offline) |
| `mode change ... not finished after 15 s` | a wheel's feedback missing or cannot reach its angle | `/wheel_driver/status`; press the old mode button to cancel | no |
| `steering .. lags .. rad behind the command` | a steering actuator is slow or stuck | check it; lower `max_steering_rate` | ✅ yes (warnings while catching up) |
| `could not start: ... expecting type ...` | wrong number type in the settings | whole numbers vs `0.0` (overview section 11) | no |

---

## Part D. Offline tests (no robot, no CAN adapter)

**Status:** ✅ 2026-10-12, again 2026-12-01 after the launch fix: 109 passed, CHAIN_OK, ROS 2 test ALL PASSED

Unplug the PEAK adapter first: the tests never touch a real adapter (the simulator refuses any interface that is not
`vcan`).
```bash
cd $REPO/tests
python3 -m pytest -q tests                  # 109 passed (about 4 minutes)
python3 chain_test.py                       # CHAIN_OK
bash ros2_system_test/run_ros2_test.sh      # RESULT: ALL PASSED (PS4 controller unplugged; needs python3-msgpack)
```
The real configuration against the simulated bus on a virtual `can0`:
```bash
sudo modprobe vcan
sudo ip link add dev can0 type vcan && sudo ip link set can0 up
python3 wheel_bus_sim.py --interface socketcan --channel can0 --config $REPO/linak_steering/config/wheel_system.yaml
ros2 launch linak_steering wheel_system.launch.py           # another terminal
sudo ip link delete can0                                    # afterwards, so it cannot be mistaken for the real one
```

## Part E. Drive watchdog test (on stands)

**Status:** ⚠️ not tested

With `sevcon_watchdog_ms: 500` each drive stops by itself 0.5 s after the PC heartbeat stops. Test on stands with
one wheel, using a copy of the settings with that value:
```bash
cp $REPO/linak_steering/config/wheel_system.yaml ~/robot_runs/watchdog.yaml   # set sevcon_watchdog_ms: 500 in the copy
ros2 launch linak_steering wheel_system.launch.py wheels:=fl steering:=none lift:=false vehicle_control:=false config:=$HOME/robot_runs/watchdog.yaml
ros2 service call /wheel_driver/enable std_srvs/srv/Trigger
ros2 topic pub -r 20 /nexus/fl_v/command std_msgs/msg/Float64 "{data: 0.2}"     # wheel turning
pkill -9 -f wheel_drive[r]                                                      # kill the driver while it turns
```
Pass: the wheel speed (`0x482` in the candump) falls to 0 within about 0.5 s.
