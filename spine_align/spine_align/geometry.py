"""Geometry of the align target: pure numpy, no ROS, so it imports and tests anywhere.

Units: metres and radians unless a name says otherwise (_mm, _deg, _dps). A Pose maps
points from its child frame to its parent frame: x_parent = R @ x_child + p.

The tool is aligned when its axis (tool_axis, a signed unit axis of the tool frame such as
"-z") lies on the screw line pointing head -> tip, with its tip a standoff short of the entry.
Roll about that axis is free; we keep the roll closest to the tool's current one.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

_AXES = {'+x': 0, '-x': 0, '+y': 1, '-y': 1, '+z': 2, '-z': 2}


@dataclass(frozen=True, eq=False)  # ndarray fields: identity equality
class Pose:
    p: np.ndarray  # shape (3,)
    R: np.ndarray  # shape (3, 3), rotation


def axis_vector(tool_axis: str) -> np.ndarray:
    """'+x' .. '-z' -> the signed unit vector; anything else raises ValueError."""
    if tool_axis not in _AXES:
        raise ValueError(f"tool_axis must be one of {sorted(_AXES)}, got {tool_axis!r}")
    v = np.zeros(3)
    v[_AXES[tool_axis]] = -1.0 if tool_axis.startswith('-') else 1.0
    return v


def compose(a: Pose, b: Pose) -> Pose:
    return Pose(a.R @ b.p + a.p, a.R @ b.R)


def inverse(a: Pose) -> Pose:
    return Pose(-a.R.T @ a.p, a.R.T)


def rotation_about(axis: np.ndarray, angle: float) -> np.ndarray:
    """The rotation by angle (rad) about a unit axis."""
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * k @ k


def _unit(v, what='vector') -> np.ndarray:
    v = np.asarray(v, dtype=float).reshape(3)
    n = float(np.linalg.norm(v))
    if not math.isfinite(n) or n < 1e-12:
        raise ValueError(f'{what} has no direction: {v}')
    return v / n


def orientation_on_axis(direction: np.ndarray, tool_axis: str, roll_ref: np.ndarray) -> np.ndarray:
    """A rotation R with R @ axis_vector(tool_axis) == direction, its roll closest to roll_ref.

    The roll: of the tool frame's two other axes, take the one whose current direction
    (roll_ref's column) keeps the most length when projected onto the plane perpendicular
    to `direction`, and point it along that projection.
    """
    d = _unit(direction, 'direction')
    a = axis_vector(tool_axis)
    k = _AXES[tool_axis]
    sign = a[k]
    columns = {k: sign * d}  # R @ (sign e_k) = d  ->  column k = sign * d

    best_i, best_v, best_n = None, None, -1.0
    for i in range(3):
        if i == k:
            continue
        col = np.asarray(roll_ref, dtype=float)[:, i]
        proj = col - (col @ d) * d
        n = float(np.linalg.norm(proj))
        if n > best_n:
            best_i, best_v, best_n = i, proj, n
    if best_n < 1e-6:  # degenerate reference: any perpendicular will do
        helper = np.eye(3)[int(np.argmin(np.abs(d)))]
        best_v = helper - (helper @ d) * d
    columns[best_i] = best_v / np.linalg.norm(best_v)

    j = 3 - k - best_i
    if (best_i + 1) % 3 == j:  # i -> j -> k cyclic: c_j = c_k x c_i
        columns[j] = np.cross(columns[k], columns[best_i])
    else:  # k -> j -> i cyclic: c_j = c_i x c_k
        columns[j] = np.cross(columns[best_i], columns[k])
    return np.column_stack([columns[0], columns[1], columns[2]])


def waypoints(T_base_drb: Pose, entry_drb: np.ndarray, direction_drb: np.ndarray, standoff_m: float,
              approach_extra_m: float, tool_axis: str, current_R: np.ndarray) -> tuple[Pose, Pose]:
    """(approach, final) tool poses in the base frame, both on the screw axis, one orientation."""
    d = T_base_drb.R @ _unit(direction_drb, 'direction')
    entry = T_base_drb.R @ np.asarray(entry_drb, dtype=float).reshape(3) + T_base_drb.p
    R = orientation_on_axis(d, tool_axis, current_R)
    approach = Pose(entry - (standoff_m + approach_extra_m) * d, R)
    final = Pose(entry - standoff_m * d, R)
    return approach, final


def rolled(pose: Pose, direction: np.ndarray, angle: float) -> Pose:
    """The pose turned in place by angle (rad) about a direction given in its parent frame."""
    return Pose(pose.p, rotation_about(_unit(direction, 'direction'), angle) @ pose.R)


def quat_from_matrix(R: np.ndarray) -> np.ndarray:
    """(w, x, y, z), w >= 0."""
    m = np.asarray(R, dtype=float)
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = np.array([(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s])
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = np.array([(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s])
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = np.array([(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s])
    q /= np.linalg.norm(q)
    return -q if q[0] < 0 else q


def matrix_from_quat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rotation_angle(Ra: np.ndarray, Rb: np.ndarray) -> float:
    """The angle (rad) of the rotation from Ra to Rb, in [0, pi]."""
    q = quat_from_matrix(np.asarray(Ra).T @ np.asarray(Rb))
    return 2.0 * math.atan2(float(np.linalg.norm(q[1:])), float(q[0]))


def ramp_duration(a: Pose, b: Pose, max_speed_mps: float, max_rot_speed_dps: float) -> float:
    """Seconds to go from a to b at the given speeds: the slower of translation and rotation."""
    if max_speed_mps <= 0 or max_rot_speed_dps <= 0:
        raise ValueError('ramp speeds must be positive')
    t_lin = float(np.linalg.norm(np.asarray(b.p) - np.asarray(a.p))) / max_speed_mps
    t_rot = math.degrees(rotation_angle(a.R, b.R)) / max_rot_speed_dps
    return max(t_lin, t_rot)


def interpolate(a: Pose, b: Pose, s: float) -> Pose:
    """Linear in position, slerp in rotation; s clamped to [0, 1]."""
    s = min(1.0, max(0.0, float(s)))
    qa, qb = quat_from_matrix(a.R), quat_from_matrix(b.R)
    dot = float(qa @ qb)
    if dot < 0:
        qb, dot = -qb, -dot
    if dot > 0.9995:
        q = qa + s * (qb - qa)
    else:
        theta = math.acos(min(1.0, dot))
        q = (math.sin((1 - s) * theta) * qa + math.sin(s * theta) * qb) / math.sin(theta)
    p = np.asarray(a.p, dtype=float) + s * (np.asarray(b.p, dtype=float) - np.asarray(a.p, dtype=float))
    return Pose(p, matrix_from_quat(q))


def axis_errors(tool: Pose, final: Pose, tool_axis: str) -> tuple[float, float]:
    """(tip distance to final.p in mm, angle between the tool axis and the target axis in deg)."""
    a = axis_vector(tool_axis)
    u, v = tool.R @ a, final.R @ a
    angle = math.atan2(float(np.linalg.norm(np.cross(u, v))), float(u @ v))
    return float(np.linalg.norm(np.asarray(tool.p) - np.asarray(final.p))) * 1000.0, math.degrees(angle)


def average_poses(poses: list[Pose]) -> Pose:
    """Mean position; rotation from the normalized mean of sign-aligned quaternions."""
    if not poses:
        raise ValueError('no poses to average')
    p = np.mean([np.asarray(x.p, dtype=float) for x in poses], axis=0)
    quats = [quat_from_matrix(x.R) for x in poses]
    ref = quats[0]
    total = np.zeros(4)
    for q in quats:
        total += q if float(q @ ref) >= 0 else -q
    return Pose(p, matrix_from_quat(total))


def plan_moved_mm(T_frozen: Pose, T_live: Pose, entry_drb: np.ndarray) -> float:
    """How far (mm) the entry point has moved between the frozen and the live DRB pose."""
    e = np.asarray(entry_drb, dtype=float).reshape(3)
    moved = (T_live.R @ e + T_live.p) - (T_frozen.R @ e + T_frozen.p)
    return float(np.linalg.norm(moved)) * 1000.0
