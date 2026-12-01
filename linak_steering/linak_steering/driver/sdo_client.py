"""SDO client for one CANopen node (pure Python, no ROS).

One client per device. Its lock allows ONE outstanding request per node, while
different nodes can work in parallel (needed to precharge all four drives at
the same time, as the old sevcon_driver.cpp:124-155 did with threads).

Replies arrive from the CAN receive thread through a queue, so waiting for a
reply never blocks the bus or the ROS executor (V1 did blocking reads inside ROS
timers, which starved its heartbeat: steer_node.py:310-348).

Timing: 1 s per attempt, 3 attempts on timeout (old library: 2 s x 3).
A refusal from the device raises SdoAbortError with the meaning of the code.
"""

import queue
import struct
import threading
import time

from .canopen import parse_sdo_reply, sdo_abort_meaning, sdo_read_request, sdo_reply_cob_id, \
    sdo_request_cob_id, sdo_write_request

SDO_TIMEOUT_S = 1.0
SDO_ATTEMPTS = 3


class SdoError(Exception):
    """Any SDO failure."""


class SdoAbortError(SdoError):
    """The device refused the request."""

    def __init__(self, node, index, sub, code):
        self.code = code
        super().__init__(f"node {node}: SDO 0x{index:04X} sub {sub} refused with 0x{code:08X} "
                         f"({sdo_abort_meaning(code)})")


class SdoTimeoutError(SdoError):
    """No reply from the device."""

    def __init__(self, node, index, sub):
        super().__init__(f"node {node}: no SDO reply for 0x{index:04X} sub {sub} "
                         f"({SDO_ATTEMPTS} x {SDO_TIMEOUT_S:.1f} s)")


class SdoClient:
    """Expedited SDO reads and writes to one node."""

    def __init__(self, can_if, node):
        self.can_if = can_if
        self.node = node
        self._replies = queue.Queue()
        self._lock = threading.Lock()
        self.abort_count = 0
        self.timeout_count = 0
        can_if.add_handler(sdo_reply_cob_id(node), lambda msg: self._replies.put(bytes(msg.data)))

    def _exchange(self, request, index, sub):
        """Send the request and return the matching reply (kind, payload). A write needs a write
        confirmation and a read a read reply (a late reply of the other kind is ignored)."""
        wanted = "read" if request[0] == 0x40 else "write_ok"
        with self._lock:
            for _attempt in range(SDO_ATTEMPTS):
                while not self._replies.empty():          # drop late replies to old requests
                    self._replies.get_nowait()
                if not self.can_if.send(sdo_request_cob_id(self.node), request):
                    time.sleep(0.1)
                    continue
                deadline = time.monotonic() + SDO_TIMEOUT_S
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    try:
                        data = self._replies.get(timeout=remaining)
                    except queue.Empty:
                        break
                    kind, r_index, r_sub, payload = parse_sdo_reply(data)
                    if kind is None or (r_index, r_sub) != (index, sub) or kind not in (wanted, "abort"):
                        continue                          # not the reply to this request
                    if kind == "abort":
                        self.abort_count += 1
                        raise SdoAbortError(self.node, index, sub, payload)
                    return kind, payload
            self.timeout_count += 1
            raise SdoTimeoutError(self.node, index, sub)

    def read_uint(self, index, sub):
        """Read an unsigned integer object."""
        _kind, payload = self._exchange(sdo_read_request(index, sub), index, sub)
        return int.from_bytes(payload, "little", signed=False)

    def read_int(self, index, sub):
        """Read a signed integer object."""
        _kind, payload = self._exchange(sdo_read_request(index, sub), index, sub)
        return int.from_bytes(payload, "little", signed=True)

    def write(self, index, sub, fmt, value):
        """Write a value packed with struct format ``fmt`` ('<B', '<H', '<h', '<I', '<i')."""
        self._exchange(sdo_write_request(index, sub, struct.pack(fmt, value)), index, sub)
