"""CANopen frame helpers (pure Python, no ROS). Builds and decodes frames only.

Follows CiA 301 (CANopen) and CiA 402 (drives) and the frames the old Nexus
software sent (the Sevcon README, sections 5-7).

COB-IDs used on the wheel bus (node = device node ID):
  0x000           NMT (PC -> device), e.g. 000#01 05 = "start node 5"
  0x080           SYNC from the PC, 20 Hz
  0x080 + node    EMCY (device -> PC): error reports
  0x180 + node    LINAK status PDO (position, current, flags, error code)
  0x200 + node    command PDO (PC -> device): Sevcon speed / LINAK position
  0x280 + node    Sevcon status PDO (status word in bytes 6-7)
  0x480 + node    Sevcon speed PDO (speed in bytes 4-7)
  0x580 / 0x600   SDO reply / request
  0x700 + node    heartbeat (boot-up frame = data 00)
"""

import struct
from dataclasses import dataclass

SYNC_COB_ID = 0x080


def emcy_cob_id(node):
    return 0x080 + node


def linak_status_cob_id(node):
    return 0x180 + node


def command_cob_id(node):
    return 0x200 + node


def sevcon_status_cob_id(node):
    return 0x280 + node


def sevcon_speed_cob_id(node):
    return 0x480 + node


def sdo_reply_cob_id(node):
    return 0x580 + node


def sdo_request_cob_id(node):
    return 0x600 + node


def heartbeat_cob_id(node):
    return 0x700 + node


# ---- NMT ------------------------------------------------------------------------------
NMT_START = 0x01        # the only NMT command the old software ever sent
NMT_STATE_NAMES = {0x00: "BOOT-UP", 0x04: "STOPPED", 0x05: "OPERATIONAL", 0x7F: "PRE-OPERATIONAL"}


def nmt_start_frame(node):
    """(cob_id, data) to start ONE node. Never broadcast (node 0).

    V1 sent the broadcast 000#0100 (steer_node.py:184), which started every
    drive on the bus without a login. The old software started each drive by
    its own ID after logging in (README 6.6).
    """
    if not 1 <= int(node) <= 127:
        raise ValueError(f"node ID must be 1..127, got {node}")
    return 0x000, bytes((NMT_START, node))


def nmt_state_name(state):
    """Readable NMT state from a heartbeat byte."""
    return NMT_STATE_NAMES.get(state & 0x7F, f"UNKNOWN(0x{state:02X})")


# ---- SDO (expedited only; README 6.1) -------------------------------------------------
SDO_ABORT_MEANINGS = {
    0x05040000: "SDO protocol timed out",
    0x05040001: "command not valid or unknown",
    0x06010000: "unsupported access to the object",
    0x06010001: "object is write-only",
    0x06010002: "object is read-only",
    0x06020000: "object does not exist",
    0x06040041: "object cannot be mapped to a PDO",
    0x06040043: "general parameter incompatibility",
    0x06060000: "hardware error",
    0x06070010: "data type / length does not match",
    0x06090011: "sub-index does not exist",
    0x06090030: "value not allowed",
    0x06090031: "value too high",
    0x06090032: "value too low",
    0x08000000: "general error",
    0x08000020: "refused (cannot be stored)",
    0x08000021: "refused because of local control",
    0x08000022: "refused in the present device state (Sevcon: usually not logged in, 0x5000)",
}


def sdo_abort_meaning(code):
    return SDO_ABORT_MEANINGS.get(code, "see the device manual")


def sdo_read_request(index, sub):
    """Expedited read request, e.g. 0x5000/1 -> 40 00 50 01 00 00 00 00."""
    return bytes((0x40, index & 0xFF, index >> 8, sub, 0, 0, 0, 0))


def sdo_write_request(index, sub, data):
    """Expedited write request with 1, 2 or 4 data bytes (little-endian).

    Example: 2 bytes 0x1234 to 0x5000/2 -> 2B 00 50 02 34 12 00 00.
    """
    command = {1: 0x2F, 2: 0x2B, 4: 0x23}.get(len(data))
    if command is None:
        raise ValueError("expedited SDO writes carry 1, 2 or 4 bytes")
    return bytes((command, index & 0xFF, index >> 8, sub)) + bytes(data).ljust(4, b"\x00")


def parse_sdo_reply(data):
    """Decode an SDO reply -> (kind, index, sub, payload).

    kind: 'read' (payload = data bytes), 'write_ok', 'abort' (payload = abort code)
    or None when the frame is not an expedited reply.
    """
    data = bytes(data)
    if len(data) < 8:
        return None, 0, 0, b""
    cmd, index, sub = data[0], data[1] | (data[2] << 8), data[3]
    if cmd == 0x80:
        return "abort", index, sub, struct.unpack("<I", data[4:8])[0]
    if cmd == 0x60:
        return "write_ok", index, sub, b""
    if cmd & 0xE0 == 0x40 and cmd & 0x02:                 # expedited upload reply
        size = 4 - ((cmd >> 2) & 0x03) if cmd & 0x01 else 4
        return "read", index, sub, data[4:4 + size]
    return None, index, sub, b""


# ---- CiA 402 (README 7; old canopen/state.cpp, command.cpp) ---------------------------
CW_DISABLE_VOLTAGE = 0x0000   # power stage off (first value the old code sent)
CW_SHUTDOWN = 0x0006          # -> Ready to switch on (status 0x21)
CW_SWITCH_ON = 0x0007         # -> Switched on (0x23)
CW_ENABLE_OPERATION = 0x000F  # -> Operation enabled (0x27): drive follows the speed
CW_DISABLE = 0x000D           # old disable: -> Switch on disabled
CW_FAULT_RESET = 0x0080       # Fault -> Switch on disabled

NOT_READY = "NOT_READY_TO_SWITCH_ON"
SWITCH_ON_DISABLED = "SWITCH_ON_DISABLED"
READY_TO_SWITCH_ON = "READY_TO_SWITCH_ON"
SWITCHED_ON = "SWITCHED_ON"
OPERATION_ENABLED = "OPERATION_ENABLED"
QUICK_STOP = "QUICK_STOP_ACTIVE"
FAULT_REACTION = "FAULT_REACTION_ACTIVE"
FAULT = "FAULT"
UNKNOWN = "UNKNOWN"


def cia402_state(statusword):
    """CiA 402 state name of a status word.

    Fault is taken from bit 3 alone, so 0x08 AND 0x28 are both FAULT.
    V1 only recognised 0x08 (steer_node.py:501).
    """
    sw = statusword & 0xFFFF
    if sw & 0x0008:
        return FAULT_REACTION if (sw & 0x004F) == 0x000F else FAULT
    if (sw & 0x004F) == 0x0000:
        return NOT_READY
    if (sw & 0x004F) == 0x0040:
        return SWITCH_ON_DISABLED
    return {0x21: READY_TO_SWITCH_ON, 0x23: SWITCHED_ON, 0x27: OPERATION_ENABLED,
            0x07: QUICK_STOP}.get(sw & 0x006F, UNKNOWN)


# ---- EMCY -----------------------------------------------------------------------------
@dataclass
class Emcy:
    """Decoded EMCY frame: CiA 301 error code, error register, vendor bytes 3-7."""

    error_code: int
    error_register: int
    vendor: bytes

    @property
    def is_reset(self):
        """Error code 0 = 'error reset / no error'."""
        return self.error_code == 0


def parse_emcy(data):
    data = bytes(data).ljust(8, b"\x00")
    return Emcy(data[0] | (data[1] << 8), data[2], data[3:8])


# ---- SocketCAN error frames (linux/can/error.h) ---------------------------------------
def describe_error_frame(can_id, data):
    """(key, text) for a SocketCAN error frame. key: BUS_OFF, ERROR_PASSIVE, WARNING,
    NO_ACK, BUS_ERROR, RESTARTED or OTHER."""
    data = bytes(data).ljust(8, b"\x00")
    parts, key = [], "OTHER"
    if can_id & 0x040:
        parts.append("BUS OFF")
        key = "BUS_OFF"
    if can_id & 0x004:
        passive = data[1] & 0x30
        parts.append("controller error " + ("passive (counter >= 128)" if passive else
                                            f"warning/overflow (0x{data[1]:02X})"))
        if key == "OTHER":
            key = "ERROR_PASSIVE" if passive else "WARNING"
    if can_id & 0x020:
        parts.append("no ACK (no other node on the bus, or wrong bitrate)")
        if key == "OTHER":
            key = "NO_ACK"
    if can_id & 0x088:
        parts.append(f"bus/protocol error (type 0x{data[2]:02X}, location 0x{data[3]:02X})")
        if key == "OTHER":
            key = "BUS_ERROR"
    if can_id & 0x100:
        parts.append("controller restarted")
        if key == "OTHER":
            key = "RESTARTED"
    return key, "; ".join(parts) or f"error frame 0x{can_id:X}"
