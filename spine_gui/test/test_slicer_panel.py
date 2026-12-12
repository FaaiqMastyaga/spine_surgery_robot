"""The dashboard's Slicer panel: what it shows for given bridge and align status."""
import math
import time

from spine_gui.slicer_panel import model

NOW = 1000.0


def bridge(**kw):
    b = dict(t=NOW, connected=True, armed=False, last_segment='', last_plan_stamp=None, reason='')
    b.update(kw)
    return b


def align(**kw):
    a = dict(t=NOW, phase='idle', segment='', position_error_mm=math.nan, angle_error_deg=math.nan,
             plan_moved_mm=math.nan, servo_status=0, reason='')
    a.update(kw)
    return a


def test_no_bridge_status_reads_no_slicer_and_cannot_arm():
    m = model(None, None, NOW)
    assert m.link_text == '○ no Slicer'
    assert m.plan_text == 'No plan'
    assert not m.armed and not m.can_arm
    assert m.warning == ''


def test_connected_bridge_can_arm_and_shows_plan():
    stamp = time.mktime((2026, 12, 11, 15, 2, 11, 0, 0, -1))
    m = model(bridge(last_segment='L4-R', last_plan_stamp=stamp), None, NOW)
    assert m.link_text == '● connected'
    assert m.plan_text == 'L4-R, received 15:02:11'
    assert m.can_arm and not m.armed


def test_holding_text_has_errors():
    m = model(bridge(armed=True),
              align(phase='holding', position_error_mm=0.61, angle_error_deg=0.44), NOW)
    assert m.phase_text == 'Holding · 0.6 mm · 0.4°'
    assert m.armed


def test_idle_text_has_no_errors():
    assert model(bridge(), align(), NOW).phase_text == 'Idle'


def test_reason_shown_as_warning():
    m = model(bridge(), align(phase='holding', position_error_mm=0.5, angle_error_deg=0.1,
                              reason='patient moved 3.0 mm since Align'), NOW)
    assert m.warning == 'patient moved 3.0 mm since Align'
    assert model(bridge(reason='Slicer link went quiet', connected=False), None, NOW).warning == \
        'Slicer link went quiet'


def test_stale_inputs_count_as_absent():
    m = model(bridge(t=NOW - 2.5, armed=True), align(t=NOW - 2.5, phase='holding'), NOW)
    assert m.link_text == '○ no Slicer'
    assert not m.armed and not m.can_arm
    assert m.phase_text == 'No status from spine_align'


def test_servo_text_names_the_halt():
    m = model(bridge(armed=True), align(phase='approaching', servo_status=2), NOW)
    assert 'singularity' in m.servo_text.lower()
