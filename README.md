# Nexus V3-6: ROS 2 wheel driver (Sevcon drives + LINAK steering and lift) with PS4 control

This Repo contains the new ROS 2 driver for the wheel system of the Nexus V3 robot **V3-6**: the four Sevcon wheel drives,
the four LINAK steering actuators and the four LINAK lift actuators on the wheel CAN bus. It drives the robot from a
**PS4 controller** or from ROS 2 topics, on Ubuntu 26.04 with ROS 2 Lyrical. It explains how it works, how to run it
step by step, and offline tests with a bus simulator.

---

## Start here

| I want to ... | Read |
|---|---|
| **understand how the driver works** (nodes, threads, states, CAN, modes, safety): the **driver overview** | [`docs/01_driver_overview.md`](docs/01_driver_overview.md) |
| **set it up and drive the robot** step by step, with every step flagged tested / not tested: the **operating guide** | [`docs/02_operating_guide.md`](docs/02_operating_guide.md) |
| know **every PS4 button** | [`docs/01_driver_overview.md`](docs/01_driver_overview.md) section 10, [`docs/02_operating_guide.md`](docs/02_operating_guide.md) step 5 |
| look up a **topic, service or setting** | [`docs/01_driver_overview.md`](docs/01_driver_overview.md) section 11 |
| decode a **CAN frame or Sevcon fault** | [`docs/01_driver_overview.md`](docs/01_driver_overview.md) section 7 |
| fix a **message in the log** | [`docs/02_operating_guide.md`](docs/02_operating_guide.md) part C |
| test a change **without the robot** | [`tests/README.md`](tests/README.md), [`docs/02_operating_guide.md`](docs/02_operating_guide.md) part D |
| log in to a **Sevcon drive** | [`SEVCON_LOGIN.md`](SEVCON_LOGIN.md) |

## Quick start (details and every command: `docs/02_operating_guide.md`)

Flags: ✅ tested on V3-6 · ⚠️ not tested yet.

| # | What | Status |
|---|---|---|
| 1 | **Once per laptop:** ROS 2 Lyrical + `python3-can can-utils joystick`; clone this repository into `~/nexus_ws/src`; `colcon build --symlink-install`; pair the PS4 controller (operating guide, Part A) | ✅ (the `git clone` line ⚠️) |
| 2 | **Bring up the CAN adapter:** `sudo ip link set can0 up type can bitrate 500000`, start a `candump` recording | ✅ |
| 3 | **Start the driver** `ros2 launch linak_steering wheel_system.launch.py` and the controller `ros2 launch ps4_teleop ps4_teleop.launch.py with_driver:=false` | ✅ |
| 4 | **Drive:** Options = enable, R2 = forward, L2 = reverse, left stick = steer, Triangle / Square / Cross = car / four-wheel / on the spot, Circle = STOP, Share = disable | ✅ (on the ground, up to 0.5 m/s) |
| 4b | lift with the D-pad | ⚠️ |
| 5 | **Finish:** Share, Ctrl-C in each terminal, stop the recording | ✅ |

## Read this before touching the robot

- The driver **never switches power** and has no PLC or E-stop code. On V3-6 the E-stop contactor is currently bypassed
  by a test jumper: **only the robot's key switch cuts power**.
- **If the driver, the laptop or the CAN adapter stops while the wheels turn, the wheel drives keep their last speed**
  (the drive watchdog `sevcon_watchdog_ms` is off by default and not tested yet).
- **Nothing moves until enable** (Options): at start the drives are off and the brakes on.
- With a PS4 controller over **Bluetooth**, a silently dropped link is noticed only after a few seconds.

## What is in this repository

```
.
├── README.md                     this file: overview and map
├── SEVCON_LOGIN.md               Sevcon drive login: value, CAN frames, where the driver uses it
├── docs/
│   ├── 01_driver_overview.md     how the driver works: facts, diagrams, files, threads, states, bus sequences,
│   │                             CAN frames and faults, formulas, vehicle modes, PS4 buttons, topics, settings,
│   │                             robot values with their ROS 1 sources, safety, design decisions, glossary
│   └── 02_operating_guide.md     copy-paste commands in order, each step flagged tested / not tested: set-up,
│                                 CAN, recording, start, drive, lift, services, one wheel at a time, shut down,
│                                 troubleshooting, offline tests, watchdog test, diagrams
├── linak_steering/               ROS 2 package: wheel_driver (all CAN work) + vehicle_control (modes, limits, odometry)
│   ├── config/wheel_system.yaml  all settings (holds the Sevcon login value)
│   ├── launch/wheel_system.launch.py
│   └── linak_steering/           driver/ (CAN, CANopen, Sevcon, LINAK, wheel_driver), vehicle/ (kinematics, controller)
├── ps4_teleop/                   ROS 2 package: PS4 controller -> drive commands and service calls
│   ├── config/ps4_teleop.yaml    button numbers, speed steps, dead zones
│   └── launch/ps4_teleop.launch.py
└── tests/                        offline tests: CAN bus simulator, pytest suite, chain test, ROS 2 system test
```

The two packages build with `colcon` when this repository is cloned into a workspace's `src/` folder; `tests/` is not
a ROS package and is ignored by colcon.

## Status (as of 2026-12-01)

| Part | Status |
|---|---|
| Start-up, enable / disable, fault stops, single-wheel speed control | ✅ tested on V3-6 (2026-10-13) |
| Four-wheel driving with the PS4 controller, all three modes, up to 0.5 m/s | ✅ tested on the ground (2026-11-04), no fault stop |
| PS4 controller by USB and by Bluetooth | ✅ tested |
| Lift (D-pad, `/nexus/lift/command_mm`) | ⚠️ not tested |
| Drive watchdog (`sevcon_watchdog_ms`) | ⚠️ not tested (off by default) |
| Driving through `/nexus/cmd_vel` without the controller | ⚠️ tested offline only |
| Offline tests | ✅ 109 passed, CHAIN_OK, ROS 2 test passed |
| Wheel radius, steering offsets of our unit | ⚠️ V3-6 values from the old software; still to measure |

## Paths in this repository

Paths in the documents are relative to the root of this repository; source paths in `docs/01_driver_overview.md`
(like `driver/sevcon_drive.py`) are relative to the package folder `linak_steering/linak_steering/` or
`ps4_teleop/ps4_teleop/` (the file table in its section 3 gives full paths from the repository root). Commands use the workspace `~/nexus_ws` with this repository in `~/nexus_ws/src`, and
`$REPO` for this repository's folder, set once per terminal: `export REPO=~/nexus_ws/src/nexus-v36-ros2-driver`.
Code comments that cite "README n" or the "Sevcon README" refer to the detailed Sevcon Gen4 reference kept with the
development notes, which is not part of this repository.
