"""Formulas and frames against the old Nexus code and the Sevcon README examples."""

import errno
import io
import math

import can
import pytest

from linak_steering.driver import can_bus
from linak_steering.driver import canopen as co
from linak_steering.driver import conversions as cv
from linak_steering.driver.config import DriverConfig, parse_wheel_list
from linak_steering.driver.sevcon_faults import SEVCON_FAULTS, sevcon_fault_text


# ---- conversions ---------------------------------------------------------------------
def test_wheel_speed_examples_from_readme():
    assert cv.wheel_rad_s_to_rpm(0.05, 144, -1) == -69          # README 8, node 1
    assert cv.wheel_rad_s_to_rpm(0.5, 144, 1) == 688
    assert cv.round_half_away(-2.5) == -3                         # like C++ round()
    for rad_s in (-1.2, 0.0, 0.3):
        for d in (-1, 1):
            rpm = rad_s * 144 / 0.104719755 * d
            assert cv.rpm_to_wheel_rad_s(rpm, 144, d) == pytest.approx(rad_s)


def test_command_payloads_match_readme_frames():
    assert cv.sevcon_command_payload(0x000F, -688, 1000).hex().upper() == "0F0050FDFFFFE803"
    assert cv.sevcon_command_payload(0x000F, -69, 1000).hex().upper() == "0F00BBFFFFFFE803"
    assert cv.linak_command_payload(660).hex().upper() == "9402FBFBFBFB0000"    # V1 layout
    assert cv.linak_command_payload(cv.LINAK_STOP)[:2] == b"\x03\xFB"


@pytest.mark.parametrize("polarity,offset", [(1, 0.0), (-1, 0.0), (1, -0.03), (-1, 0.02)])
def test_steering_round_trip(polarity, offset):
    for angle in (-0.3, 0.0, 0.33):
        mm = cv.steering_rad_to_mm(angle, polarity, offset)
        assert cv.steering_mm_to_rad(mm, polarity, offset) == pytest.approx(angle, abs=1e-3)


def test_steering_formula_and_limits():
    assert cv.steering_rad_to_mm(0.0, 1, 0.0) == pytest.approx(66.055)
    assert cv.steering_rad_to_mm(math.radians(10), -1, 0.0) == pytest.approx(66.055 - 33.237)
    assert cv.steering_rad_to_mm(-0.03, 1, -0.03) == pytest.approx(66.055)       # offset first
    lo, hi = cv.steering_angle_limits(1, 0.0, 300.0)
    assert math.degrees(lo) == pytest.approx(-19.874, abs=0.01) and math.degrees(hi) == pytest.approx(70.38, abs=0.05)
    assert cv.steering_angle_limits(-1, 0, 300)[0] < math.radians(-52.2)        # on-the-spot fits


def test_linak_codes_and_synchronised_speeds():
    assert cv.mm_to_linak_code(66.0) == 660
    assert cv.mm_to_linak_code(-0.1) is None and cv.mm_to_linak_code(6425.6) is None
    assert cv.linak_code_to_mm(0xFE00) is None
    s = cv.synchronised_speeds({"a": 100.0, "b": 60.0}, {"a": 50.0, "b": 50.0})
    assert s == {"a": 200, "b": 40}                                              # old controller
    assert cv.synchronised_speeds({"a": 50.0}, {"a": 50.0})["a"] == cv.LINAK_DEFAULT


# ---- CANopen frames ------------------------------------------------------------------
def test_frames_match_readme():
    assert co.sdo_read_request(0x5000, 1).hex().upper() == "4000500100000000"
    assert co.sdo_write_request(0x5000, 2, (0x1234).to_bytes(2, "little")).hex().upper() == "2B00500234120000"
    assert co.sdo_write_request(0x6C11, 2, (0x1800).to_bytes(2, "little")).hex().upper() == "2B116C0200180000"
    assert co.sdo_write_request(0x5180, 0, b"\x01").hex().upper() == "2F80510001000000"
    assert co.nmt_start_frame(3) == (0x000, b"\x01\x03")
    with pytest.raises(ValueError):
        co.nmt_start_frame(0)                     # no broadcast (V1 sent 000#0100)
    assert (co.command_cob_id(2), co.sevcon_status_cob_id(2), co.sevcon_speed_cob_id(2),
            co.linak_status_cob_id(6), co.heartbeat_cob_id(69)) == (0x202, 0x282, 0x482, 0x186, 0x745)


def test_sdo_reply_parsing():
    assert co.parse_sdo_reply(bytes.fromhex("4F00500104000000")) == ("read", 0x5000, 1, b"\x04")
    assert co.parse_sdo_reply(bytes.fromhex("4B171000F4010000"))[3] == b"\xF4\x01"
    assert co.parse_sdo_reply(bytes.fromhex("6000500200000000"))[0] == "write_ok"
    assert co.parse_sdo_reply(bytes.fromhex("80116C0222000008")) == ("abort", 0x6C11, 2, 0x08000022)
    assert "not logged in" in co.sdo_abort_meaning(0x08000022)


@pytest.mark.parametrize("sw,state", [(0x40, co.SWITCH_ON_DISABLED), (0x21, co.READY_TO_SWITCH_ON),
                                      (0x23, co.SWITCHED_ON), (0x27, co.OPERATION_ENABLED),
                                      (0x08, co.FAULT), (0x28, co.FAULT), (0x0F, co.FAULT_REACTION)])
def test_cia402_states(sw, state):
    assert co.cia402_state(sw) == state            # 0x28 = fault too (V1 missed it)


def test_emcy_fault_table_and_error_frames():
    emcy = co.parse_emcy(bytes.fromhex("0010010351000000"))
    assert emcy.error_code == 0x1000 and emcy.vendor[0] | (emcy.vendor[1] << 8) == 0x5103
    assert len(SEVCON_FAULTS) == 244
    assert "precharge" in sevcon_fault_text(0x51C2)[1]
    assert co.describe_error_frame(0x040, bytes(8))[0] == "BUS_OFF"
    assert co.describe_error_frame(0x004, bytes((0, 0x20)) + bytes(6))[0] == "ERROR_PASSIVE"


# ---- configuration -------------------------------------------------------------------
def test_config():
    with pytest.raises(ValueError):
        DriverConfig().validate()                  # no password
    DriverConfig(sevcon_password=1).validate()
    DriverConfig(wheels=()).validate()            # no drives: password not needed
    with pytest.raises(ValueError):
        DriverConfig(sevcon_password=1, speed_method="can").validate()
    assert parse_wheel_list("all") == ("fr", "fl", "bl", "br")
    assert parse_wheel_list("bl, fr") == ("fr", "bl") and parse_wheel_list("none") == ()
    with pytest.raises(ValueError):
        parse_wheel_list("rr")


# ---- CAN interface messages (2026-10-12, real ROS 2 run with can0 missing / down / removed) ----
def test_socketcan_check_names_the_fix(monkeypatch):
    with pytest.raises(OSError, match="does not exist.*ip link set nexus_none up type can bitrate 500000"):
        can_bus.check_socketcan_up("nexus_none")
    monkeypatch.setattr(can_bus.os.path, "isdir", lambda _p: True)
    monkeypatch.setattr(can_bus, "open", lambda *_a, **_k: io.StringIO("0x80\n"), raising=False)   # IFF_UP off
    with pytest.raises(OSError, match="is down"):
        can_bus.check_socketcan_up("can0")
    monkeypatch.setattr(can_bus, "open", lambda *_a, **_k: io.StringIO("0x1\n"), raising=False)
    can_bus.check_socketcan_up("can0")                            # up: no error


class _FailingBus:
    def __init__(self, code):
        self.code = code

    def send(self, msg, timeout=None):
        raise can.CanOperationError("Failed to transmit", self.code)


@pytest.mark.parametrize("code, state, text", [(errno.ENETDOWN, "DOWN", "is down"),
                                               (errno.ENXIO, "REMOVED", "restart the driver"),
                                               (errno.ENOBUFS, "UNKNOWN", "buffer full")])
def test_send_error_says_what_happened(code, state, text):
    logs = []
    cif = can_bus.CanInterface("socketcan", "can0", lambda lvl, t: logs.append(t), bus=_FailingBus(code))
    assert cif.send(0x745, b"\x05") is False and cif.tx_errors == 1
    assert cif.bus_state == state and text in logs[0], logs
