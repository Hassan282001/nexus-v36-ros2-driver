# Tests for linak_steering + ps4_teleop without the robot

Not part of the robot packages: kept here so the driver can be checked on any computer.
Nothing here ever uses a real CAN adapter: python-can's in-process "virtual" bus, its "udp_multicast" bus between
programs on this computer, or a virtual SocketCAN interface. The simulator checks the interface's kernel type
(`ip -details -json link show <name>` -> `vcan`) and refuses anything else, whatever the name: a virtual `can0`
is allowed, the real PEAK adapter is not.

Software (`docs/02_operating_guide.md` A1): ROS 2 Lyrical, `python3-can`, `python3-pytest` (comes with `ros-dev-tools`); `python3-msgpack`
only for the udp_multicast ROS 2 test.

| File | What it is |
|---|---|
| `wheel_bus_sim.py` | simulator of the wheel bus: 4 Sevcons (login, precharge, brake output, CiA 402, NMT, stored PDO layouts, heartbeat consumer, faults, reboot, main power on/off) and 4 steering + 4 lift LINAKs (heartbeat, error codes, motion, current limits). Options: `--fault-node N --fault-after S --fault-id 0x....`, `--main-power off`, `--no-lift` |
| `tests/test_units.py` | formulas and CAN frames against the old code and the Sevcon README; CAN interface messages (missing / down / removed) |
| `tests/test_vehicle.py` | kinematics of every mode, odometry, safe mode changes, limits, command timeout logged once |
| `tests/test_system.py` | the real driver against the simulator: start-up, enable, driving, faults, reboot, timeouts, STOP / disable during enable, crashed previous run (all drives made safe at once), drives that do not confirm off, enable refused during a disable, decoded 0x1016 heartbeat consumer, status-PDO layout check, watchdog, shutdown order, SDO fallback |
| `tests/test_teleop.py` | PS4 controls with a simulated controller, quick taps, R2 held while enabling, controller lost (disable), the /dev/input reader |
| `chain_test.py` + `ros_stub/` | PS4 -> teleop node -> vehicle_control node -> wheel_driver node -> simulator with a small stand-in for rclpy (run by hand, see below) |
| `ros2_system_test/` | the same chain with the real ROS 2: builds the packages in /tmp, runs the launch file, drives with a simulated PS4 controller, stops with Ctrl-C |

## 1. Python tests
```bash
cd $REPO/tests
python3 -m pytest -q tests          # 109 passed, about 4 minutes
python3 chain_test.py               # ends with CHAIN_OK
```

## 2. Full ROS 2 test
Unplug the PS4 controller first (its real /joy messages would mix with the simulated ones).
```bash
bash ros2_system_test/run_ros2_test.sh          # udp_multicast; ends with RESULT: ALL PASSED
bash ros2_system_test/run_ros2_test.sh --vcan   # same on a virtual SocketCAN vcan0, created first with:
#   sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set vcan0 up
#   (afterwards: sudo ip link delete vcan0)
```
One PASS/FAIL line per check; logs in /tmp/nexus_ros2_test_logs. Uses ROS_DOMAIN_ID 77 and localhost only.

## 3. The robot's real configuration on a virtual can0
No adapter plugged in. Exactly the robot's setup, with the unchanged config and launch files:
```bash
sudo modprobe vcan && sudo ip link add dev can0 type vcan && sudo ip link set can0 up
python3 wheel_bus_sim.py --interface socketcan --channel can0 \
    --config $REPO/linak_steering/config/wheel_system.yaml
ros2 launch linak_steering wheel_system.launch.py      # or ps4_teleop.launch.py with a real controller
candump -L can0,0:0,#FFFFFFFF > test.log               # optional recording
sudo ip link delete can0                               # afterwards
```

The packages are found in the repository root (the folder above `tests/`); to test another copy set
`NEXUS_PKG_DIR` to the folder that holds `linak_steering/` and `ps4_teleop/`. `LINAK_TEST_LOG_DIR=<dir>` saves the bus traffic of each pytest
scenario in candump format.

Last full run 2026-12-01 (109 passed, CHAIN_OK, ROS 2 test ALL PASSED; first full run 2026-10-12) on Ubuntu 26.04.1, ROS 2 Lyrical (Fast DDS), Python 3.14.4, python-can 4.6.1.
