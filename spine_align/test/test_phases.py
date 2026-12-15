"""Contracts for spine_align.phases: preconditions and the phase machine."""
from dataclasses import replace

import pytest

from spine_align import phases as ph

OK = ph.Preconditions(robot_enabled=True, robot_faulted=False, servo_alive=True, lock_present=True,
                      lock_check='ok', drb_age_s=0.02, start_distance_m=0.1, mode='hold', gate_ok=True)

LOCKING_TEXT = 'camera lock missing: wait for the aligner to lock'
NONE_TEXT = 'camera lock check not running'
UNVERIFIED_TEXT = 'camera lock unverified: keep the end effector in view of the camera'
STALE_TEXT = 'camera lock stale: camera or robot base moved; find the cause, then re-lock'


def check(pre):
    return ph.check(pre, drb_max_age_s=0.15, max_start_distance_m=0.30)


def test_check_passes_when_all_ok():
    assert check(OK) is None


@pytest.mark.parametrize('change, reason', [
    (dict(mode='follow'), 'mode not supported yet'),
    (dict(gate_ok=False), 'Robot not armed on the dashboard'),
    (dict(robot_enabled=False), 'robot not enabled'),
    (dict(robot_faulted=True), 'robot in fault'),
    (dict(servo_alive=False), 'Servo not running: start it on the dashboard'),
    (dict(lock_present=False), 'camera lock missing: wait for the aligner to lock'),
    (dict(lock_check='locking'), LOCKING_TEXT),
    (dict(lock_check='none'), NONE_TEXT),
    (dict(lock_check='unverified'), UNVERIFIED_TEXT),
    (dict(lock_check='stale'), STALE_TEXT),
    (dict(lock_check='bogus'), NONE_TEXT),
    (dict(drb_age_s=None), 'DRB not visible'),
    (dict(drb_age_s=0.4), 'DRB not visible'),
    (dict(start_distance_m=0.42), 'move closer first: jog or home (start is 420 mm away, limit 300 mm)'),
])
def test_check_order_and_texts(change, reason):
    assert check(replace(OK, **change)) == reason


def test_check_reports_first_failure_in_order():
    pre = replace(OK, mode='follow', robot_enabled=False, drb_age_s=None)
    assert check(pre) == 'mode not supported yet'
    assert check(replace(pre, mode='hold')) == 'robot not enabled'


def moving_machine():
    m = ph.AlignMachine()
    m.start('L4-R', 'abc')
    return m


def test_happy_path_phases():
    m = ph.AlignMachine()
    assert m.phase == 'idle'
    m.start('L4-R', 'abc')
    assert (m.phase, m.segment, m.request_id) == ('approaching', 'L4-R', 'abc')
    m.on_settled()
    assert m.phase == 'aligning'
    m.on_settled()
    assert m.phase == 'holding'
    assert m.retract() is True
    assert m.phase == 'retracting'
    m.on_settled()
    assert m.phase == 'idle'


def test_start_while_moving_raises():
    m = moving_machine()
    with pytest.raises(ValueError):
        m.start('L5-L', 'def')


def test_start_again_from_holding_or_stopped():
    m = moving_machine()
    m.on_settled()
    m.on_settled()
    m.start('L5-L', 'def')
    assert m.phase == 'approaching'
    m.stop('x')
    m.start('L5-L', 'ghi')
    assert (m.phase, m.reason) == ('approaching', '')


def test_retract_refused_when_idle():
    m = ph.AlignMachine()
    assert m.retract() is False
    assert m.phase == 'idle'


def test_on_settled_is_noop_when_not_moving():
    m = ph.AlignMachine()
    m.on_settled()
    assert m.phase == 'idle'


def test_stop_and_fail_from_any_phase():
    m = moving_machine()
    m.stop('stopped by request')
    assert (m.phase, m.reason) == ('stopped', 'stopped by request')
    m.fail('TF lookup failed')
    assert (m.phase, m.reason) == ('error', 'TF lookup failed')


def test_servo_halt_stops_motion_with_reason():
    m = moving_machine()
    m.on_servo_status(2)
    assert (m.phase, m.reason) == ('stopped', 'Stopped: too close to a singularity')


def test_servo_decelerate_does_not_stop():
    m = moving_machine()
    m.on_servo_status(1)
    assert m.phase == 'approaching'


def test_servo_halt_while_holding_does_not_stop():
    m = moving_machine()
    m.on_settled()
    m.on_settled()
    m.on_servo_status(5)
    assert m.phase == 'holding'


def test_disarm_stops_motion_and_hold():
    m = moving_machine()
    m.on_gate(armed=False, last_bridge_status_age_s=0.1)
    assert (m.phase, m.reason) == ('stopped', 'disarmed on the dashboard')
    h = moving_machine()
    h.on_settled()
    h.on_settled()
    h.on_gate(armed=False, last_bridge_status_age_s=0.1)
    assert h.phase == 'stopped'


def test_stale_gate_stops_motion():
    m = moving_machine()
    m.on_settled()  # aligning
    m.on_gate(armed=True, last_bridge_status_age_s=1.5)
    assert (m.phase, m.reason) == ('stopped', 'Slicer bridge not responding')


def test_gate_ignored_when_idle():
    m = ph.AlignMachine()
    m.on_gate(armed=False, last_bridge_status_age_s=99.0)
    assert m.phase == 'idle'


def test_streams_target():
    m = ph.AlignMachine()
    seen = {m.phase: m.streams_target}
    m.start('L4-R', 'a')
    seen[m.phase] = m.streams_target
    m.on_settled()
    seen[m.phase] = m.streams_target
    m.on_settled()
    seen[m.phase] = m.streams_target
    m.retract()
    seen[m.phase] = m.streams_target
    m.stop('x')
    seen[m.phase] = m.streams_target
    m.fail('y')
    seen[m.phase] = m.streams_target
    assert seen == {'idle': False, 'approaching': True, 'aligning': True, 'holding': True,
                    'retracting': True, 'stopped': False, 'error': False}


def test_settle_counter_needs_consecutive_cycles_after_ramp():
    c = ph.SettleCounter(cycles=3)
    assert c.update(ramp_done=False, pos_mm=0.0, ang_deg=0.0, tol_mm=1.0, tol_deg=1.0) is False
    assert c.update(True, 0.5, 0.5, 1.0, 1.0) is False
    assert c.update(True, 0.5, 0.5, 1.0, 1.0) is False
    assert c.update(True, 2.0, 0.5, 1.0, 1.0) is False  # one bad tick resets
    assert [c.update(True, 0.5, 0.5, 1.0, 1.0) for _ in range(3)] == [False, False, True]


def test_settle_counter_reset():
    c = ph.SettleCounter(cycles=1)
    c.update(True, 0.0, 0.0, 1.0, 1.0)
    c.reset()
    assert c.update(False, 0.0, 0.0, 1.0, 1.0) is False


def test_lock_check_after_lock_present_before_drb():
    pre = replace(OK, lock_check='stale', drb_age_s=None)
    assert check(pre) == STALE_TEXT
    assert check(replace(pre, lock_present=False)) == LOCKING_TEXT


@pytest.mark.parametrize('state, age_s, required, expected', [
    (None, 0.0, True, 'none'),
    ('ok', 1.5, True, 'none'),
    ('stale', 0.2, True, 'stale'),
    ('ok', 0.2, True, 'ok'),
    (None, 9.0, False, 'ok'),
    ('stale', 0.2, False, 'ok'),
])
def test_lock_check_state(state, age_s, required, expected):
    assert ph.lock_check_state(state, age_s, required) == expected


@pytest.mark.parametrize('state, text', [
    ('unverified', UNVERIFIED_TEXT), ('none', NONE_TEXT), ('ok', ''), ('stale', ''), ('locking', ''),
])
def test_lock_check_warning(state, text):
    assert ph.lock_check_warning(state) == text


def machine_in(phase):
    m = moving_machine()
    if phase in ('aligning', 'holding'):
        m.on_settled()
    if phase == 'holding':
        m.on_settled()
    if phase == 'retracting':
        m.retract()
    assert m.phase == phase
    return m


@pytest.mark.parametrize('phase', ['approaching', 'aligning', 'holding', 'retracting'])
@pytest.mark.parametrize('state, text', [('stale', STALE_TEXT), ('locking', LOCKING_TEXT)])
def test_on_lock_check_stops_streaming_on_stale_and_locking(phase, state, text):
    m = machine_in(phase)
    m.on_lock_check(state)
    assert (m.phase, m.reason) == ('stopped', text)


@pytest.mark.parametrize('state', ['unverified', 'none', 'ok'])
def test_on_lock_check_ignores_warn_states(state):
    m = machine_in('holding')
    m.on_lock_check(state)
    assert m.phase == 'holding'


def test_on_lock_check_ignores_idle():
    m = ph.AlignMachine()
    m.on_lock_check('stale')
    assert m.phase == 'idle'


def test_unreachable_plan_is_refused_last():
    pre = replace(OK, reach_problem='joint 3 would reach its limit')
    assert check(pre) == 'joint 3 would reach its limit'
    assert check(replace(pre, start_distance_m=0.42)).startswith('move closer first')
