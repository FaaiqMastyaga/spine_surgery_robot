"""Contracts for slicer_bridge.protocol (v1, newline-delimited JSON)."""
import json
import math
from pathlib import Path

import pytest

from slicer_bridge import protocol as pr

EXAMPLES = Path(__file__).with_name('protocol_v1_examples.jsonl').read_bytes().splitlines()


def lines(*msgs):
    return b''.join(pr.encode(m) for m in msgs)


def test_line_buffer_two_messages_one_packet():
    buf = pr.LineBuffer()
    assert buf.feed(lines({'type': 'ping'}, {'type': 'stop', 'id': 's1'})) == [
        {'type': 'ping'}, {'type': 'stop', 'id': 's1'}]


def test_line_buffer_message_split_across_packets():
    buf = pr.LineBuffer()
    data = lines({'type': 'retract', 'id': 'r1'})
    assert buf.feed(data[:7]) == []
    assert buf.feed(data[7:]) == [{'type': 'retract', 'id': 'r1'}]


def test_line_buffer_drops_bad_utf8_and_bad_json_and_keeps_going():
    buf = pr.LineBuffer()
    out = buf.feed(b'\xff\xfe\n{"type": oops}\n' + lines({'type': 'ping'}))
    assert out == [{'type': 'ping'}]
    assert buf.dropped == 2


def test_line_buffer_drops_nan_and_non_objects():
    buf = pr.LineBuffer()
    assert buf.feed(b'{"x": NaN}\n[1, 2]\n{"y": Infinity}\n') == []
    assert buf.dropped == 3


def test_line_buffer_drops_overlong_line():
    buf = pr.LineBuffer(max_line_bytes=64)
    assert buf.feed(b'{"a": "' + b'x' * 100) == []
    assert buf.dropped == 1
    assert buf.feed(b'"}\n' + lines({'type': 'ping'})) == [{'type': 'ping'}]


def test_examples_roundtrip():
    buf = pr.LineBuffer()
    parsed = buf.feed(b'\n'.join(EXAMPLES) + b'\n')
    assert buf.dropped == 1  # the NaN line is not JSON
    assert len(parsed) == len(EXAMPLES) - 1
    for msg in parsed:
        assert json.loads(pr.encode(msg)) == msg


def example(type_, key=None, value=None):
    for raw in EXAMPLES:
        try:
            msg = json.loads(raw, parse_constant=lambda c: (_ for _ in ()).throw(ValueError(c)))
        except ValueError:
            continue
        if msg['type'] == type_ and '_expect' not in msg and (key is None or msg.get(key) == value):
            return msg
    raise KeyError(type_)


def test_builders_match_examples():
    assert pr.hello(standoff_mm=100.0) == example('hello', 'server', 'slicer_bridge')
    assert pr.reply('a1', False, 'Robot not armed on the dashboard') == example('reply')
    assert pr.status(dict(armed=True, robot_ready=True, phase='holding', segment='L4-R', request_id='a1',
                          position_error_mm=0.6, angle_error_deg=0.4, plan_moved_mm=math.nan,
                          reason='')) == example('status')


def test_status_requires_every_field():
    with pytest.raises(KeyError):
        pr.status(dict(armed=True))


def test_align_converts_mm_to_m():
    req = pr.parse_align(example('align'))
    assert req.request_id == 'a1' and req.segment == 'L4-R' and req.drb_tool == 'drb_globus'
    assert req.entry_m == pytest.approx((0.0125, -0.003, 0.040))
    assert req.direction == pytest.approx((0.0, 0.6, -0.8))
    assert req.length_m == pytest.approx(0.045)
    assert req.mode == 'hold'


def test_align_normalizes_direction():
    msg = dict(example('align'), direction=[0.0, 3.0, -4.0])
    assert pr.parse_align(msg).direction == pytest.approx((0.0, 0.6, -0.8))


@pytest.mark.parametrize('field, value, words', [
    ('direction', [0.0, 0.0, 0.0], 'direction'),
    ('direction', [float('nan'), 0.0, 1.0], 'direction'),
    ('entry_mm', [float('inf'), 0.0, 0.0], 'entry_mm'),
    ('entry_mm', [1.0, 2.0], 'entry_mm'),
    ('length_mm', 0.0, 'length_mm'),
    ('segment', '', 'segment'),
    ('drb_file_sha256', 'xyz', 'drb_file_sha256'),
])
def test_align_rejects_non_finite_and_zero_direction(field, value, words):
    with pytest.raises(pr.ProtocolError, match=words):
        pr.parse_align(dict(example('align'), **{field: value}))


def test_align_rejects_missing_field():
    msg = example('align')
    del msg['segment']
    with pytest.raises(pr.ProtocolError, match='segment'):
        pr.parse_align(msg)


def test_encode_refuses_nan():
    with pytest.raises(ValueError):
        pr.encode({'x': math.nan})
