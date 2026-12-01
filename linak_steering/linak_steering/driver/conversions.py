"""Unit conversions and CAN payloads (pure Python, no ROS).

Every formula is the one the old ROS 1 code used; its source is named in the
docstring so it can be checked line by line.
"""

import math

RPM_PER_RAD_S = 1.0 / 0.104719755   # old constant (profile_velocity.cpp:6)

# LINAK steering stroke <-> wheel angle (old profile_position_linak.cpp)
MM_PER_DEG = 3.3237                 # convertToMM, lines 218/220
MM_AT_ZERO_DEG = 66.055
DEG_PER_MM = 0.3009                 # retreivePositionData, line 142
DEG_AT_ZERO_MM = -19.874

# LINAK special values in the position field (old profile_position_linak.cpp:175-213)
LINAK_CLEAR_ERROR = 0xFB00          # 64256: clear the error code
LINAK_STOP = 0xFB03                 # 64259: stop where you are
LINAK_POSITION_LOST = 0xFE00        # 65024: reported by the actuator, needs service
LINAK_DEFAULT = 0xFB                # "use the actuator's own default" in bytes 2-5


def round_half_away(x):
    """Round like C++ ``round()`` (half away from zero), as the old code did."""
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


# ---- wheel speed ---------------------------------------------------------------------
def wheel_rad_s_to_rpm(rad_s, gear_ratio, direction):
    """Wheel speed (rad/s, + = forward) -> Sevcon target speed 0x60FF (motor rpm).

    Old profile_velocity.cpp:132-148: rpm = rad/s x gear / 0.104719755, negated
    for direction -1, rounded. Example: 0.05 rad/s, gear 144, fr (-1) -> -69 rpm.
    """
    return round_half_away(direction * rad_s * gear_ratio * RPM_PER_RAD_S)


def rpm_to_wheel_rad_s(rpm, gear_ratio, direction):
    """Sevcon velocity feedback (motor rpm) -> wheel speed (rad/s, + = forward)."""
    return direction * rpm * 0.104719755 / gear_ratio


# ---- steering angle ------------------------------------------------------------------
def steering_rad_to_mm(angle_rad, polarity, offset_rad):
    """Steering angle (rad, + = wheel turned left) -> LINAK stroke (mm).

    Old steering_controller.cpp:124-127 and profile_position_linak.cpp:215-221:
    subtract the offset, to degrees, mm = polarity x 3.3237 x deg + 66.055.
    """
    deg = math.degrees(angle_rad - offset_rad)
    return polarity * MM_PER_DEG * deg + MM_AT_ZERO_DEG


def steering_mm_to_rad(mm, polarity, offset_rad):
    """LINAK stroke (mm) -> steering angle (rad).

    Old profile_position_linak.cpp:142-147: deg = 0.3009 x mm - 19.874, to rad,
    negated for polarity -1, plus the offset.
    """
    deg = DEG_PER_MM * mm + DEG_AT_ZERO_MM
    return polarity * math.radians(deg) + offset_rad


def steering_angle_limits(polarity, offset_rad, stroke_mm):
    """(lowest, highest) steering angle in rad that fits inside 0..stroke mm.

    Exact inverse of ``steering_rad_to_mm``, so the limits map to 0 and stroke mm.
    Polarity +1 wheels reach about -19.9 .. +70.4 deg, polarity -1 wheels
    -70.4 .. +19.9 deg (plus the offset).
    """
    a = math.radians((0.0 - MM_AT_ZERO_DEG) / (polarity * MM_PER_DEG)) + offset_rad
    b = math.radians((stroke_mm - MM_AT_ZERO_DEG) / (polarity * MM_PER_DEG)) + offset_rad
    return min(a, b), max(a, b)


# ---- LINAK position codes ------------------------------------------------------------
def mm_to_linak_code(mm):
    """Stroke in mm -> LINAK position (0.1 mm units), or None if it is not a valid position.

    Codes from 0xFB00 up are commands (clear error, stop ...), so a position must
    stay below 0xFB00 (old profile_position_linak.cpp:284-318).
    """
    if mm is None or not math.isfinite(mm):
        return None
    code = round_half_away(mm * 10.0)
    return code if 0 <= code < LINAK_CLEAR_ERROR else None


def linak_code_to_mm(code):
    """LINAK position feedback (0.1 mm units) -> mm, or None for a special value."""
    return None if code >= LINAK_CLEAR_ERROR else code / 10.0


def synchronised_speeds(target_mm, current_mm, max_speed=200, min_speed=20, deadband_mm=0.5):
    """LINAK speed byte per actuator so that all steering actuators arrive together.

    Old steering_controller.cpp:220-246: the actuator with the largest move gets
    200 (100 %), the others a proportional share. Two fixes: if nothing has to
    move, the default byte is used (the old code divided by zero), and every
    move gets at least ``min_speed`` (the old code could send speed 0).
    ``target_mm``/``current_mm``: dicts wheel -> mm (current None = unknown).
    """
    diffs = {k: (None if current_mm.get(k) is None else abs(t - current_mm[k]))
             for k, t in target_mm.items()}
    known = [d for d in diffs.values() if d is not None]
    largest = max(known) if known else 0.0
    speeds = {}
    for key, diff in diffs.items():
        if diff is None:
            speeds[key] = max_speed
        elif largest < deadband_mm:
            speeds[key] = LINAK_DEFAULT
        elif diff < deadband_mm:
            speeds[key] = min_speed
        else:
            speeds[key] = max(min_speed, min(max_speed, round_half_away(max_speed * diff / largest)))
    return speeds


# ---- CAN payloads --------------------------------------------------------------------
def linak_command_payload(position_code, speed=LINAK_DEFAULT):
    """8-byte LINAK command PDO (COB-ID 0x200 + node).

    Layout (old linak_node.cpp:114, same as V1 steer_node.py:41-43): position U16,
    current, speed, soft start, soft stop, 2 unused bytes. 0xFB = actuator default.
    """
    return bytes((position_code & 0xFF, (position_code >> 8) & 0xFF,
                  LINAK_DEFAULT, speed & 0xFF, LINAK_DEFAULT, LINAK_DEFAULT, 0, 0))


def sevcon_command_payload(controlword, target_rpm, max_torque):
    """8-byte Sevcon command PDO (0x200 + node): control word U16, target speed I32, max torque U16.

    Layout stored in the drives and used by the old code (sevcon_node.cpp:77-82).
    Example: 0F 00 BB FF FF FF E8 03 = enable operation, -69 rpm, torque 1000.
    """
    return (int(controlword).to_bytes(2, "little")
            + int(target_rpm).to_bytes(4, "little", signed=True)
            + int(max_torque).to_bytes(2, "little"))
