"""The IntraopPlanner <-> ROS link, protocol v1: newline-delimited UTF-8 JSON, one object per line.

Standard library only. Units: mm in every field ending in _mm; `direction` is a unit vector
(normalized again here). This module is the only place mm become m.

Slicer -> ROS: hello, ping, align, retract, stop.   ROS -> Slicer: hello, reply, status.
IntraopPlanner's Core/robot_protocol.py is the other side; both test against the same
examples (test/protocol_v1_examples.jsonl, copied byte for byte).
"""
from __future__ import annotations

import json
import logging
import math
import re
from dataclasses import dataclass

PROTOCOL_VERSION = 1
SERVER_NAME = 'slicer_bridge'
STATUS_FIELDS = ('armed', 'robot_ready', 'phase', 'segment', 'request_id', 'position_error_mm',
                 'angle_error_deg', 'plan_moved_mm', 'reason')
_SHA256 = re.compile(r'^[0-9a-fA-F]{64}$')
_log = logging.getLogger(__name__)


class ProtocolError(ValueError):
    """A message that is valid JSON but not a valid protocol message."""


def _reject_constant(name):
    raise ValueError(f'{name} is not JSON')


class LineBuffer:
    """Splits a byte stream into JSON objects. Bad lines are logged, counted and dropped."""

    def __init__(self, max_line_bytes: int = 65536):
        self.max_line_bytes = max_line_bytes
        self.dropped = 0
        self._pending = b''
        self._skipping = False  # inside an overlong line: drop until its newline

    def feed(self, data: bytes) -> list[dict]:
        out = []
        self._pending += data
        while True:
            nl = self._pending.find(b'\n')
            if nl < 0:
                if len(self._pending) > self.max_line_bytes:
                    if not self._skipping:
                        self._drop('line longer than %d bytes' % self.max_line_bytes)
                    self._skipping, self._pending = True, b''
                return out
            line, self._pending = self._pending[:nl], self._pending[nl + 1:]
            if self._skipping:
                self._skipping = False
                continue
            if not line.strip():
                continue
            try:
                msg = json.loads(line.decode('utf-8'), parse_constant=_reject_constant)
            except (UnicodeDecodeError, ValueError) as e:
                self._drop(f'not JSON: {e}')
                continue
            if not isinstance(msg, dict):
                self._drop('not a JSON object')
                continue
            out.append(msg)

    def _drop(self, why):
        self.dropped += 1
        _log.warning('dropped a line from the link: %s', why)


def encode(msg: dict) -> bytes:
    """Compact JSON plus a newline. NaN and infinities raise ValueError."""
    return json.dumps(msg, separators=(',', ':'), allow_nan=False).encode('utf-8') + b'\n'


@dataclass(frozen=True)
class AlignRequest:
    request_id: str
    segment: str
    drb_tool: str
    drb_file_sha256: str
    entry_m: tuple
    direction: tuple
    length_m: float
    mode: str


def _field(msg, name):
    if name not in msg:
        raise ProtocolError(f'align: missing {name}')
    return msg[name]


def _text(msg, name):
    value = _field(msg, name)
    if not isinstance(value, str) or not value:
        raise ProtocolError(f'align: {name} must be a non-empty string')
    return value


def _vector(msg, name):
    value = _field(msg, name)
    if not isinstance(value, list) or len(value) != 3:
        raise ProtocolError(f'align: {name} must be 3 numbers')
    try:
        v = tuple(float(x) for x in value)
    except (TypeError, ValueError):
        raise ProtocolError(f'align: {name} must be 3 numbers') from None
    if not all(math.isfinite(x) for x in v):
        raise ProtocolError(f'align: {name} must be finite')
    return v


def parse_align(msg: dict) -> AlignRequest:
    """The align message as an AlignRequest in metres, direction normalized."""
    entry = _vector(msg, 'entry_mm')
    direction = _vector(msg, 'direction')
    norm = math.sqrt(sum(x * x for x in direction))
    if norm < 1e-9:
        raise ProtocolError('align: direction is zero')
    try:
        length = float(_field(msg, 'length_mm'))
    except (TypeError, ValueError):
        raise ProtocolError('align: length_mm must be a number') from None
    if not math.isfinite(length) or length <= 0:
        raise ProtocolError('align: length_mm must be positive')
    sha = _text(msg, 'drb_file_sha256')
    if not _SHA256.match(sha):
        raise ProtocolError('align: drb_file_sha256 must be 64 hex digits')
    return AlignRequest(
        request_id=str(_field(msg, 'id')), segment=_text(msg, 'segment'), drb_tool=_text(msg, 'drb_tool'),
        drb_file_sha256=sha.lower(), entry_m=tuple(x / 1000.0 for x in entry),
        direction=tuple(x / norm for x in direction), length_m=length / 1000.0, mode=_text(msg, 'mode'))


def hello(standoff_mm: float) -> dict:
    return {'type': 'hello', 'protocol': PROTOCOL_VERSION, 'server': SERVER_NAME, 'standoff_mm': float(standoff_mm)}


def reply(request_id: str, accepted: bool, reason: str = '') -> dict:
    return {'type': 'reply', 'id': request_id, 'accepted': bool(accepted), 'reason': reason}


def status(fields: dict) -> dict:
    """A status message from exactly STATUS_FIELDS (KeyError if one is missing). NaN -> null."""
    msg = {'type': 'status'}
    for name in STATUS_FIELDS:
        value = fields[name]
        if isinstance(value, float) and not math.isfinite(value):
            value = None
        msg[name] = value
    return msg
