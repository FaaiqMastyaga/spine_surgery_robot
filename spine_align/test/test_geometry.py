"""Contracts for spine_align.geometry (pure numpy; metres and radians)."""
import math

import numpy as np
import pytest

from spine_align import geometry as g


def rot(axis, deg):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    a = math.radians(deg)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


def pose(p=(0, 0, 0), R=None):
    return g.Pose(np.asarray(p, dtype=float), np.eye(3) if R is None else np.asarray(R, dtype=float))


def assert_rotation(R):
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-9)


def test_tool_points_into_patient():
    direction = np.array([0.3, -0.2, -0.9])
    direction /= np.linalg.norm(direction)
    R = g.orientation_on_axis(direction, '-z', np.eye(3))
    assert np.allclose(R @ np.array([0.0, 0.0, -1.0]), direction, atol=1e-9)
    assert_rotation(R)


def test_waypoints_positions():
    approach, final = g.waypoints(pose(), np.zeros(3), np.array([0.0, 0.0, -1.0]), 0.10, 0.10, '-z', np.eye(3))
    assert np.allclose(approach.p, [0, 0, 0.20], atol=1e-12)
    assert np.allclose(final.p, [0, 0, 0.10], atol=1e-12)
    assert np.allclose(approach.R, final.R)


def test_waypoints_through_drb_pose():
    T = pose((1.0, 2.0, 3.0), rot((0, 0, 1), 90))
    entry = np.array([0.1, 0.0, 0.0])
    direction = np.array([1.0, 0.0, 0.0])
    _, final = g.waypoints(T, entry, direction, 0.10, 0.10, '-z', np.eye(3))
    d_base = T.R @ direction  # (0, 1, 0)
    assert np.allclose(final.p, T.R @ entry + T.p - 0.10 * d_base, atol=1e-12)  # (1, 2.0, 3)
    assert np.allclose(final.R @ np.array([0, 0, -1.0]), d_base, atol=1e-9)


def test_roll_choice_keeps_current_roll():
    current = rot((1, 1, 0), 140)  # some orientation
    direction = current @ np.array([0.0, 0.0, -1.0])  # the tool already lies on the axis
    assert np.allclose(g.orientation_on_axis(direction, '-z', current), current, atol=1e-9)


def test_roll_choice_when_tool_points_opposite():
    direction = np.array([0.0, 0.0, 1.0])  # tool -Z currently points along -direction
    R = g.orientation_on_axis(direction, '-z', np.eye(3))
    assert_rotation(R)
    assert np.allclose(R @ np.array([0, 0, -1.0]), direction, atol=1e-9)


def test_ramp_duration_takes_slower_of_translation_and_rotation():
    a = pose()
    b = pose((0.03, 0, 0), rot((0, 0, 1), 90))
    assert g.ramp_duration(a, b, 0.03, 10.0) == pytest.approx(9.0)
    assert g.ramp_duration(a, pose((0.03, 0, 0)), 0.03, 10.0) == pytest.approx(1.0)


def test_interpolate_endpoints_and_clamp():
    a = pose((0, 0, 0))
    b = pose((0.1, -0.2, 0.3), rot((1, 2, 3), 70))
    for s, expected in ((0.0, a), (1.0, b), (1.7, b), (-0.5, a)):
        out = g.interpolate(a, b, s)
        assert np.allclose(out.p, expected.p, atol=1e-12)
        assert np.allclose(out.R, expected.R, atol=1e-9)
    mid = g.interpolate(a, b, 0.5)
    assert np.allclose(mid.p, [0.05, -0.1, 0.15])
    assert_rotation(mid.R)


def test_axis_errors_ignore_roll():
    final = pose((0.1, 0.2, 0.3), rot((0, 1, 0), 30))
    rolled = pose(final.p, final.R @ rot((0, 0, 1), 40))  # 40° about the tool's own Z
    pos_mm, ang_deg = g.axis_errors(rolled, final, '-z')
    assert pos_mm == pytest.approx(0.0, abs=1e-9)
    assert ang_deg == pytest.approx(0.0, abs=1e-6)


def test_axis_errors_measure_offset_and_tilt():
    final = pose((0, 0, 0))
    tool = pose((0.003, 0.004, 0.0), rot((1, 0, 0), 2))
    pos_mm, ang_deg = g.axis_errors(tool, final, '-z')
    assert pos_mm == pytest.approx(5.0)
    assert ang_deg == pytest.approx(2.0)


def test_average_poses_handles_quaternion_sign_flip():
    R = rot((0, 0, 1), 179.0)
    S = rot((0, 0, 1), -179.0)  # 2° away across ±180°
    avg = g.average_poses([pose((0, 0, 0), R), pose((0.002, 0, 0), S)])
    assert np.allclose(avg.p, [0.001, 0, 0])
    assert np.allclose(avg.R, rot((0, 0, 1), 180.0), atol=1e-9)


def test_plan_moved_mm():
    frozen = pose((0.5, 0, 0.3), rot((0, 0, 1), 20))
    live = pose(frozen.p + np.array([0.003, 0, 0]), frozen.R)
    assert g.plan_moved_mm(frozen, live, np.array([0.01, 0.02, 0.03])) == pytest.approx(3.0)


def test_axis_vector_rejects_unknown():
    assert np.allclose(g.axis_vector('-z'), [0, 0, -1])
    assert np.allclose(g.axis_vector('+x'), [1, 0, 0])
    with pytest.raises(ValueError):
        g.axis_vector('z')


def test_compose_and_inverse():
    a = pose((1, 2, 3), rot((1, 0, 0), 30))
    b = pose((-0.5, 0.1, 0), rot((0, 1, 0), -50))
    c = g.compose(a, b)
    assert np.allclose(c.R, a.R @ b.R)
    assert np.allclose(c.p, a.R @ b.p + a.p)
    ident = g.compose(a, g.inverse(a))
    assert np.allclose(ident.p, 0, atol=1e-12)
    assert np.allclose(ident.R, np.eye(3), atol=1e-12)
