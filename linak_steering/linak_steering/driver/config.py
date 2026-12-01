"""Robot constants and the driver's settings (pure Python, no ROS).

Two kinds of values live here:

1. FIXED HARDWARE FACTS of the Nexus V3 wheel system. They are the same on every
   V3 robot and come straight from the old ROS 1 launch file
   ``nexus_can/application/launch/v3/drive.launch``. They are constants, not
   parameters, so nobody can change them by accident.

2. ``DriverConfig``: the few settings someone may need to change.
   The ROS node fills it from ``config/wheel_system.yaml`` (it holds the Sevcon login value:
   see SEVCON_LOGIN.md).

Wheel names: fr = front right, fl = front left, bl = back left, br = back right.
"""

from dataclasses import dataclass, field

WHEELS = ("fr", "fl", "bl", "br")

# ---- Sevcon Gen4 wheel drives (drive.launch:47-75, 104-108) ------------------------
SEVCON_NODE_ID = {"fr": 1, "fl": 2, "bl": 3, "br": 4}
# Motor rpm sign for "wheel turns forward". Old polarity_map: false = -1 (fr and br).
SEVCON_DIRECTION = {"fr": -1, "fl": 1, "bl": 1, "br": -1}
GEAR_RATIO = 144.0                  # motor turns per wheel turn (old gear_map)

# ---- LINAK steering actuators (drive.launch:77-80, 129-133) -------------------------
STEERING_NODE_ID = {"fr": 5, "fl": 6, "bl": 7, "br": 8}
# Sign in "mm = sign x 3.3237 x deg + 66.055". Old polarity_map: true = +1.
STEERING_POLARITY = {"fr": 1, "fl": -1, "bl": 1, "br": -1}
STEERING_STROKE_MM = 300.0          # valid stroke 0..300 mm

# ---- LINAK frame-height ("lift") actuators, already used by V1 (steer_node.py:26) -
LIFT_NODE_IDS = (9, 10, 11, 12)     # fr, fl, bl, br
LIFT_STROKE_MM = 350.0              # drive.launch:135-138

# ---- PC heartbeat for the LINAKs ----------------------------------------------------
# The PC sends 0x700 + 69 = 0x745 (data 05). The old linak_driver.cpp:107 sent it at 40 Hz;
# this driver sends it at 20 Hz from its control loop, as V1 did (LINAK timeout 500 ms).
# V1 used 0x701, which is the heartbeat ID of Sevcon node 1: two senders on one
# CAN ID cause bus errors (one of the causes of the 2026-10-09 problems).
LINAK_MASTER_NODE_ID = 69

SPEED_METHODS = ("auto", "pdo", "sdo")


def parse_wheel_list(text):
    """'all' | 'none' | 'fr,bl' -> tuple of wheel names in fr, fl, bl, br order."""
    text = str(text).strip().lower()
    if text in ("", "all"):
        return WHEELS
    if text == "none":
        return ()
    chosen = {t.strip() for t in text.split(",") if t.strip()}
    unknown = chosen - set(WHEELS)
    if unknown:
        raise ValueError(f"unknown wheel name(s) {sorted(unknown)}: use fr, fl, bl, br, all or none")
    return tuple(w for w in WHEELS if w in chosen)


@dataclass
class DriverConfig:
    """Settings of the wheel_driver node. Defaults = robot V3-6 values."""

    can_interface: str = "socketcan"   # python-can interface ('virtual' only for offline tests)
    can_channel: str = "can0"          # CAN interface name (old robot: canslow)
    sevcon_password: int = 0           # Sevcon login value: only in the config file
    speed_method: str = "auto"         # 'auto', 'pdo' or 'sdo' (see sevcon_drive.py)
    wheels: tuple = WHEELS             # wheel drives this driver enables and drives
    steering: tuple = WHEELS           # steering actuators this driver uses
    lift_enabled: bool = True          # the four frame-height actuators
    lift_min_mm: float = 120.0         # lowest lift target (old height_min_limit, V3-4/5/6)
    max_wheel_speed_rad_s: float = 1.5  # hard limit per wheel (1.5 rad/s = 0.59 m/s)
    sevcon_watchdog_ms: int = 0        # >0: drives stop by themselves if the PC heartbeat stops (off = old system)
    # Steering zero offsets fr, fl, bl, br (rad). V3-6 values from bcs-v3-6.launch:4-7.
    steering_offsets_rad: dict = field(default_factory=lambda: {"fr": -0.03, "fl": 0.0,
                                                                "bl": 0.02, "br": 0.02})

    def validate(self):
        """Raise ValueError with a clear message for a setting that cannot work."""
        if self.speed_method not in SPEED_METHODS:
            raise ValueError(f"speed_method must be one of {SPEED_METHODS}, not {self.speed_method!r}")
        if self.wheels and int(self.sevcon_password) <= 0:
            raise ValueError("sevcon_password is not set: put the value (SEVCON_LOGIN.md) "
                             "in config/wheel_system.yaml")
        if not 0.0 <= self.lift_min_mm < LIFT_STROKE_MM:
            raise ValueError(f"lift_min_mm must be 0..{LIFT_STROKE_MM:.0f}")
        if self.max_wheel_speed_rad_s <= 0:
            raise ValueError("max_wheel_speed_rad_s must be positive")
        if not (self.sevcon_watchdog_ms == 0 or 100 <= self.sevcon_watchdog_ms <= 5000):
            raise ValueError("sevcon_watchdog_ms must be 0 (off) or 100..5000")
        if set(self.steering_offsets_rad) != set(WHEELS):
            raise ValueError("steering_offsets_rad needs 4 values (fr, fl, bl, br)")
        return self
