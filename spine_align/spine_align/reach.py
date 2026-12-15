"""Can the arm follow the approach, and with which tool roll? Pure numpy, no ROS.

MoveIt Servo halts when a joint comes within its joint_limit_margin of a limit. The roll about the
screw axis is free, and the wrist sits well off that axis, so the roll decides how far the elbow
folds. choose_roll() follows the straight path start -> approach -> final the way Servo does (from
the current joints, step by step) and takes the smallest roll that keeps every joint clear.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Optional

import numpy as np

from . import geometry as geo

ROLL_STEP_DEG = 5.0
PATH_STEP_M = 0.020      # joints are checked at least this often along the path
PATH_STEP_DEG = 5.0
ELBOW = 2                # index of the joint that folds the arm (elfin_joint3)

_IK_ITERATIONS = 30
_IK_TOLERANCE = 1e-6     # m and rad
_IK_DAMPING = 1e-6
_IK_MAX_STEP = 0.1       # m and rad, per iteration


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    x, y, z = np.eye(3)
    return geo.rotation_about(z, yaw) @ geo.rotation_about(y, pitch) @ geo.rotation_about(x, roll)


def _floats(element, name: str, default: str) -> list[float]:
    return [float(v) for v in (default if element is None else element.get(name, default)).split()]


class Arm:
    """A serial chain of revolute joints, read from a URDF."""

    def __init__(self, links, names, lower, upper):
        self._links = links  # [(offset p, offset R, axis or None)], base to tool
        self.names = names
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)

    @classmethod
    def from_urdf(cls, xml: str, base: str, tool: str) -> 'Arm':
        by_child = {j.find('child').get('link'): j for j in ET.fromstring(xml).findall('joint')}
        chain, link = [], tool
        while link != base:
            if link not in by_child:
                raise ValueError(f'no chain from {base} to {tool} in the robot description')
            chain.insert(0, by_child[link])
            link = by_child[link].find('parent').get('link')

        links, names, lower, upper = [], [], [], []
        for joint in chain:
            origin, axis = joint.find('origin'), None
            if joint.get('type') == 'revolute':
                axis = np.array(_floats(joint.find('axis'), 'xyz', '1 0 0'))
                axis = axis / np.linalg.norm(axis)
                names.append(joint.get('name'))
                lower.append(float(joint.find('limit').get('lower')))
                upper.append(float(joint.find('limit').get('upper')))
            elif joint.get('type') != 'fixed':
                raise ValueError(f"{joint.get('name')}: unsupported joint type {joint.get('type')}")
            links.append((np.array(_floats(origin, 'xyz', '0 0 0')),
                          _rpy_matrix(*_floats(origin, 'rpy', '0 0 0')), axis))
        return cls(links, names, lower, upper)

    def _fk_jacobian(self, q) -> tuple[geo.Pose, np.ndarray]:
        p, R, origins, axes = np.zeros(3), np.eye(3), [], []
        for offset_p, offset_R, axis in self._links:
            p, R = p + R @ offset_p, R @ offset_R
            if axis is not None:
                origins.append(p)
                axes.append(R @ axis)
                R = R @ geo.rotation_about(axis, q[len(axes) - 1])
        z = np.array(axes)
        return geo.Pose(p, R), np.vstack([np.cross(z, p - np.array(origins)).T, z.T])

    def fk(self, q) -> geo.Pose:
        return self._fk_jacobian(q)[0]

    def ik(self, pose: geo.Pose, seed) -> Optional[np.ndarray]:
        """The joints that reach the pose, followed from a nearby seed; None if they do not."""
        q = np.array(seed, dtype=float)
        for _ in range(_IK_ITERATIONS):
            tool, jacobian = self._fk_jacobian(q)
            turn = geo.quat_from_matrix(pose.R @ tool.R.T)  # w >= 0: the short way round
            sin_half = float(np.linalg.norm(turn[1:]))
            angle = 2.0 * math.atan2(sin_half, float(turn[0]))
            rotation = turn[1:] * (angle / sin_half if sin_half > 1e-12 else 2.0)
            error = np.concatenate([pose.p - tool.p, rotation])
            size = float(np.linalg.norm(error))
            if size < _IK_TOLERANCE:
                return q
            error *= min(1.0, _IK_MAX_STEP / size)
            q = q + jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + _IK_DAMPING * np.eye(6), error)
        return None

    def clearance(self, q) -> np.ndarray:
        """Each joint's distance (rad) to its nearer limit; negative past it."""
        return np.minimum(q - self.lower, self.upper - q)


@dataclass(frozen=True, eq=False)
class RollChoice:
    roll_deg: float = 0.0
    approach: Optional[geo.Pose] = None   # None when there is a problem
    final: Optional[geo.Pose] = None
    problem: str = ''                     # why no roll works, for the operator


def _path(start: geo.Pose, goal: geo.Pose):
    steps = max(1, math.ceil(max(float(np.linalg.norm(goal.p - start.p)) / PATH_STEP_M,
                                 math.degrees(geo.rotation_angle(start.R, goal.R)) / PATH_STEP_DEG)))
    return (geo.interpolate(start, goal, i / steps) for i in range(1, steps + 1))


def _shortfall(arm: Arm, q_start, waypoints, clearance_rad: float) -> Optional[np.ndarray]:
    """Per joint, the most (rad) it comes short of its clearance along the path; <= 0 is clear.

    A joint that starts inside the clearance may stay there but must not get closer to its limit,
    and has to be clear again at every waypoint after the start. None: the arm cannot follow.
    """
    q = np.asarray(q_start, dtype=float)
    floor = np.minimum(clearance_rad, arm.clearance(q) - 1e-6)
    worst = np.full(len(q), -np.inf)
    for start, goal in zip(waypoints, waypoints[1:]):
        for pose in _path(start, goal):
            q = arm.ik(pose, q)
            if q is None:
                return None
            worst = np.maximum(worst, floor - arm.clearance(q))
        worst = np.maximum(worst, clearance_rad - arm.clearance(q))
    return worst


def choose_roll(arm: Arm, q_start, start: geo.Pose, approach: geo.Pose, final: geo.Pose,
                direction: np.ndarray, clearance_rad: float, max_roll_deg: float) -> RollChoice:
    """The smallest roll about `direction` (base frame), up to +-max_roll_deg, that keeps every
    joint clearance_rad from its limits along start -> approach -> final."""
    best = None  # the joints' shortfall of the roll that came closest
    magnitudes = np.append(np.arange(0.0, max_roll_deg, ROLL_STEP_DEG), max_roll_deg)
    for magnitude in magnitudes:
        clear = []
        for roll in ((magnitude, -magnitude) if magnitude else (0.0,)):
            rolled = [geo.rolled(w, direction, math.radians(roll)) for w in (approach, final)]
            short = _shortfall(arm, q_start, [start, *rolled], clearance_rad)
            if short is None:
                continue
            if short.max() <= 0:
                clear.append((short.max(), roll, rolled))
            elif best is None or short.max() < best.max():
                best = short
        if clear:
            _, roll, rolled = min(clear, key=lambda c: c[0])
            return RollChoice(float(roll), *rolled)

    if best is None:
        return RollChoice(problem='the arm cannot reach the screw axis: move the patient or the robot base')
    joint = int(np.argmax(best))
    advice = ('move the patient further from the robot base' if joint == ELBOW
              else 'jog the arm or move the patient')
    return RollChoice(problem=f'joint {joint + 1} would reach its limit, even with the tool rolled '
                              f'up to {max_roll_deg:.0f}°: {advice}')
