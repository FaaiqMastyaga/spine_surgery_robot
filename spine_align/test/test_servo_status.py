"""Contracts for spine_align.servo_status (Humble moveit_servo StatusCode)."""
from spine_align import servo_status as s


def test_known_codes_read_in_words():
    assert s.text(-1) == 'Servo status invalid'
    assert s.text(0) == 'OK'
    assert s.text(1) == 'Slowing down: approaching a singularity'
    assert s.text(2) == 'Stopped: too close to a singularity'
    assert s.text(3) == 'Slowing down: approaching a collision'
    assert s.text(4) == 'Stopped: collision'
    assert s.text(5) == 'Stopped: a joint is at its limit'
    assert s.text(6) == 'Slowing down: leaving a singularity'


def test_servo_text_unknown_code():
    assert s.text(42) == 'Servo status 42'


def test_halts_are_singularity_collision_and_joint_bound():
    assert [c for c in range(-1, 8) if s.is_halt(c)] == [2, 4, 5]
