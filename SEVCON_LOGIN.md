# Sevcon drive login

> The login value of the robot's Sevcon Gen4 wheel drives (supplier: Heinzmann). Logging in allows writing drive
> settings. Reading objects needs no login (general Sevcon behaviour, not something this driver relies on).

## The value

| Item | Value | Where |
|---|---|---|
| **Password** | **19423** decimal = **0x4BDF** | this driver: `linak_steering/config/wheel_system.yaml` (`sevcon_password`); never in the code. Same value as the original ROS 1 code (`sevcon_node.cpp:28`) |
| Written to | object **0x5000 sub 2** "Password (16 bit)", UNSIGNED16 | `linak_steering/linak_steering/driver/sevcon_drive.py` (`login`, around line 296) |
| Check | object **0x5000 sub 1** "Access level indication" (0-5); **4** = logged in (`REQUIRED_ACCESS_LEVEL`) | `driver/sevcon_drive.py:50, 296-310` |

## How this driver uses it
At start-up all four drives are logged in at the same time: read 0x5000/1; if below 4, write the password to
0x5000/2 and read again; it must be 4, otherwise the drive is not started (`login only reached access level ...`).
The login is repeated automatically after a drive restarts (a restarted Sevcon has lost it). `config.py` refuses to
start when `sevcon_password` is missing.

## CAN frames (node n = 1-4: front-right, front-left, back-left, back-right; `can0`, 500 kbit/s)
```
60n#4000500100000000   read 0x5000/1 (access level)
58n#4F005001xx000000   reply: xx = level. If 04: already logged in, stop here
60n#2B005002DF4B0000   write 0x5000/2 = 0x4BDF (19423), little-endian, 2-byte expedited SDO
58n#6000500200000000   accepted (a reply starting with 80 = refused; bytes 4-7 = SDO abort code)
60n#4000500100000000   read the level again
58n#4F00500104000000   level 04 = logged in
```
With can-utils, node 1 (with the driver stopped):
```bash
cansend can0 601#4000500100000000     # read level (watch the reply with: candump can0,581:7FF)
cansend can0 601#2B005002DF4B0000   # log in
```

## Things to know
- The login is **lost at every power cycle or NMT reset**; the driver logs in again by itself.
- Level 4 is the highest level for customers (5 is the manufacturer's), and logins are recorded in the drive's event
  log: both from Sevcon's general documentation, not checked on these drives.
- Generic CANopen tools can **lock themselves out** of a Sevcon (they reset nodes, remap PDOs, write 0x6060/0x1016);
  this driver never writes the mode, the PDO layouts or 0x1005 / 0x5902.
- If the level stays below 4 after the login frame, the drive may need a user ID (0x5000/3) or another password:
  contact Heinzmann.
