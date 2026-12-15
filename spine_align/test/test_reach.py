"""Contracts for spine_align.reach: joint limits along the path, and the choice of tool roll.

ELFIN is the arm's chain from /robot_description (elfin10_l, pen_tip_link). The recorded case is the
hardware run of 2026-12-15 that Servo halted on elfin_joint3.
"""
import math

import numpy as np
import pytest

from spine_align import geometry as g
from spine_align import reach

_JOINTS = [  # name, parent, child, xyz, rpy, limit (None: fixed)
    ('base', 'elfin_base_link', 'elfin_base', '0 0 0', '0 0 0', None),
    ('elfin_joint1', 'elfin_base', 'l1', '0 0 0.26', '0 0 0', 3.14),
    ('elfin_joint2', 'l1', 'l2', '0 0 0', '1.5708 0 0', 2.35),
    ('elfin_joint3', 'l2', 'l3', '0 0.6 0', '3.1416 0 1.5708', 2.61),
    ('elfin_joint4', 'l3', 'l4', '0 0 0', '1.5708 0 1.5708', 3.14),
    ('elfin_joint5', 'l4', 'l5', '0 0 0.7', '-1.5708 0 0', 2.56),
    ('elfin_joint6', 'l5', 'l6', '0 0 0', '1.5708 0 0', 3.14),
    ('end', 'l6', 'elfin_end_link', '0 0 0.1735', '0 0 0', None),
    ('holder', 'elfin_end_link', 'marker_holder_link', '0 0 0', '0 0 1.972222654', None),
    ('tip', 'marker_holder_link', 'pen_tip_link', '0 -0.150 0.134', '-1.57 3.14 0', None),
]


def _joint_xml(name, parent, child, xyz, rpy, limit):
    kind = 'fixed' if limit is None else 'revolute'
    extra = '' if limit is None else f'<axis xyz="0 0 1"/><limit lower="{-limit}" upper="{limit}"/>'
    return (f'<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/>'
            f'<origin xyz="{xyz}" rpy="{rpy}"/>{extra}</joint>')


# the <transmission>/<ros2_control> joints of the real description carry no child link
ELFIN = ('<robot name="elfin10_l"><transmission><joint name="elfin_joint1"/></transmission>'
         + ''.join(_joint_xml(*j) for j in _JOINTS) + '</robot>')

Q_START = np.array([0.932, -0.3872, 2.2138, -0.0865, -1.359, -0.5192])
Q_HALTED = np.array([1.0462715634826985, 0.017487064043716992, 2.508995018915331,
                     0.022772400434020134, -1.256468380503982, -0.5651039038757996])
DRB = g.Pose(np.array([0.09241133862336859, 0.8580976782565473, 0.1616381918505082]),
             g.matrix_from_quat(np.array([-0.025899103616359807, -0.061477008709835114,
                                          0.02202198407416631, 0.9975293710209224])))
ENTRY = np.array([-0.34519761462803905, 0.21032854844750618, -0.13749989109803135])
DIRECTION = np.array([-0.19155513, -0.23038964, -0.9540583])


@pytest.fixture
def arm():
    return reach.Arm.from_urdf(ELFIN, 'elfin_base_link', 'pen_tip_link')


def recorded(arm, q, shift=(0.0, 0.0, 0.0)):
    """(start, approach, final, direction in base) of the recorded plan, the patient shifted."""
    start = arm.fk(q)
    drb = g.Pose(DRB.p + np.asarray(shift), DRB.R)
    approach, final = g.waypoints(drb, ENTRY, DIRECTION, 0.10, 0.10, '-z', start.R)
    return start, approach, final, drb.R @ DIRECTION / np.linalg.norm(DIRECTION)


def choose(arm, q, shift=(0.0, 0.0, 0.0), clearance=0.2, max_roll_deg=60.0):
    start, approach, final, d = recorded(arm, q, shift)
    return reach.choose_roll(arm, q, start, approach, final, d, clearance, max_roll_deg)


def away(metres):
    """A shift of the patient straight away from the robot base, in the recorded direction."""
    return metres * np.array([0.462, 0.661, 0.0]) / math.hypot(0.462, 0.661)


def test_fk_matches_the_robot_tf(arm):
    tip = arm.fk(Q_HALTED)  # against TF elfin_base_link -> pen_tip_link at those joints
    assert np.allclose(tip.p, [0.40250540106, 0.63566564068, 0.26389418999], atol=1e-5)
    R = g.matrix_from_quat(np.array([0.9429717750516107, 0.1409676558740121,
                                     -0.11571049188601629, -0.2784662161212682]))
    assert g.rotation_angle(tip.R, R) < 1e-5


def test_from_urdf_reads_names_and_limits(arm):
    assert arm.names == [f'elfin_joint{i}' for i in range(1, 7)]
    assert np.allclose(arm.upper, [3.14, 2.35, 2.61, 3.14, 2.56, 3.14])
    assert np.allclose(arm.lower, -arm.upper)


def test_from_urdf_without_the_tool_frame_raises():
    with pytest.raises(ValueError, match='no_such_link'):
        reach.Arm.from_urdf(ELFIN, 'elfin_base_link', 'no_such_link')


def test_ik_returns_to_the_same_joints(arm):
    q = arm.ik(arm.fk(Q_START), Q_START + 0.05)
    assert np.allclose(q, Q_START, atol=1e-4)


def test_ik_out_of_reach_is_none(arm):
    far = g.Pose(np.array([3.0, 0.0, 0.3]), arm.fk(Q_START).R)
    assert arm.ik(far, Q_START) is None


def test_recorded_run_needs_joint3_past_the_servo_halt(arm):
    start, approach, final, _ = recorded(arm, Q_HALTED)
    q = arm.ik(approach, Q_HALTED)
    assert q[2] == pytest.approx(2.530, abs=0.002)  # Servo halts at 2.61 - 0.1


def test_roll_is_kept_when_the_path_is_clear(arm):
    choice = choose(arm, Q_START, shift=away(0.15))
    assert (choice.problem, choice.roll_deg) == ('', 0.0)


def test_recorded_run_gets_a_roll_that_clears_the_whole_path(arm):
    choice = choose(arm, Q_START)
    assert choice.problem == ''
    assert 0 < abs(choice.roll_deg) <= 60
    q, start = Q_START, arm.fk(Q_START)
    for a, b in ((start, choice.approach), (choice.approach, choice.final)):
        for s in np.linspace(0, 1, 60):
            q = arm.ik(g.interpolate(a, b, s), q)
            assert np.min(np.minimum(q - arm.lower, arm.upper - q)) > 0.199


def test_chosen_roll_is_the_smallest_that_clears(arm):
    roll = abs(choose(arm, Q_START).roll_deg)
    assert choose(arm, Q_START, max_roll_deg=roll - reach.ROLL_STEP_DEG).problem != ''


def test_rolled_waypoints_stay_on_the_screw_axis(arm):
    _, approach, final, d = recorded(arm, Q_START)
    choice = choose(arm, Q_START)
    for rolled, plain in ((choice.approach, approach), (choice.final, final)):
        assert np.allclose(rolled.p, plain.p, atol=1e-12)
        assert np.allclose(rolled.R @ [0, 0, -1], d, atol=1e-6)
        assert math.degrees(g.rotation_angle(rolled.R, plain.R)) == pytest.approx(abs(choice.roll_deg), abs=1e-3)


def test_starts_from_a_joint_already_near_its_limit(arm):
    """After a halt joint 3 sits inside the clearance: an Align that only leads away may run."""
    assert choose(arm, Q_HALTED, shift=away(0.20)).problem == ''


def test_refuses_when_the_elbow_stays_folded(arm):
    choice = choose(arm, Q_START, shift=away(-0.25))
    assert choice.problem == ('joint 3 would reach its limit, even with the tool rolled up to 60°: '
                              'move the patient further from the robot base')
    assert choice.approach is None and choice.final is None


def test_refuses_out_of_reach(arm):
    choice = choose(arm, Q_START, shift=away(1.5))
    assert choice.problem == 'the arm cannot reach the screw axis: move the patient or the robot base'


def test_small_cap_reports_that_cap(arm):
    assert 'up to 5°' in choose(arm, Q_START, max_roll_deg=5.0).problem
