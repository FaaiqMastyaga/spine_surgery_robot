"""The align executive's rules: when an Align may start, and how its phases move. Pure, no ROS.

Phases: idle, approaching, aligning, holding, retracting, stopped, error.
approaching -> aligning -> holding as each waypoint settles; retract from approaching, aligning
or holding goes retracting -> idle. stop(reason) and fail(reason) end any phase.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from . import servo_status

IDLE, APPROACHING, ALIGNING, HOLDING, RETRACTING, STOPPED, ERROR = (
    'idle', 'approaching', 'aligning', 'holding', 'retracting', 'stopped', 'error')
MOVING = frozenset((APPROACHING, ALIGNING, RETRACTING))
STREAMING = MOVING | {HOLDING}
SUPPORTED_MODES = ('hold',)

# Age (s) of the bridge's last status beyond which a move stops.
BRIDGE_STALE_S = 1.0

# Age (s) of the camera lock check's last status beyond which it counts as 'none'.
LOCK_CHECK_STALE_S = 1.0

# The camera lock check's states (spine_camera_lock /camera_lock/status, plus 'none' when it is
# silent) other than 'ok', and what the operator is told.
LOCK_REASONS = {
    'locking': 'camera lock missing: wait for the aligner to lock',
    'none': 'camera lock check not running',
    'unverified': 'camera lock unverified: keep the end effector in view of the camera',
    'stale': 'camera lock stale: camera or robot base moved; find the cause, then re-lock',
}
# While streaming, these stop the arm; the others only warn.
LOCK_STOPS = ('stale', 'locking')


def lock_check_state(state: Optional[str], age_s: float, required: bool) -> str:
    """The lock check state to act on: 'ok' when the check is not required, 'none' when silent."""
    if not required:
        return 'ok'
    if state is None or age_s > LOCK_CHECK_STALE_S:
        return 'none'
    return state


def lock_check_warning(state: str) -> str:
    """The warning to show for a lock check state that does not stop the arm, else ''."""
    return LOCK_REASONS[state] if state in ('unverified', 'none') else ''


@dataclass(frozen=True)
class Preconditions:
    robot_enabled: bool
    robot_faulted: bool
    servo_alive: bool            # a /servo_node/status message within 0.5 s
    lock_present: bool           # the base <- camera lock is on TF
    lock_check: str              # lock_check_state(): ok, locking, none, unverified or stale
    drb_age_s: Optional[float]   # None: the DRB was never seen
    start_distance_m: float      # from the tool to the approach waypoint
    mode: str
    gate_ok: bool                # armed per a fresh bridge status (or the gate is not required)
    reach_problem: str = ''      # reach.choose_roll(): why the joints cannot follow the path


def check(pre: Preconditions, drb_max_age_s: float, max_start_distance_m: float) -> Optional[str]:
    """The first reason an Align may not start, or None."""
    if pre.mode not in SUPPORTED_MODES:
        return 'mode not supported yet'
    if not pre.gate_ok:
        return 'Robot not armed on the dashboard'
    if not pre.robot_enabled:
        return 'robot not enabled'
    if pre.robot_faulted:
        return 'robot in fault'
    if not pre.servo_alive:
        return 'Servo not running: start it on the dashboard'
    if not pre.lock_present:
        return 'camera lock missing: wait for the aligner to lock'
    if pre.lock_check != 'ok':
        return LOCK_REASONS.get(pre.lock_check, LOCK_REASONS['none'])
    if pre.drb_age_s is None or pre.drb_age_s > drb_max_age_s:
        return 'DRB not visible'
    if pre.start_distance_m > max_start_distance_m:
        return (f'move closer first: jog or home (start is {pre.start_distance_m * 1000:.0f} mm away, '
                f'limit {max_start_distance_m * 1000:.0f} mm)')
    return pre.reach_problem or None


class AlignMachine:
    def __init__(self):
        self.phase = IDLE
        self.reason = ''
        self.segment = ''
        self.request_id = ''

    @property
    def streams_target(self) -> bool:
        return self.phase in STREAMING

    def start(self, segment: str, request_id: str) -> None:
        if self.phase in MOVING:
            raise ValueError(f'cannot start while {self.phase}')
        self.phase, self.reason, self.segment, self.request_id = APPROACHING, '', segment, request_id

    def on_settled(self) -> None:
        self.phase = {APPROACHING: ALIGNING, ALIGNING: HOLDING, RETRACTING: IDLE}.get(self.phase, self.phase)

    def retract(self) -> bool:
        if self.phase not in (APPROACHING, ALIGNING, HOLDING):
            return False
        self.phase, self.reason = RETRACTING, ''
        return True

    def stop(self, reason: str) -> None:
        self.phase, self.reason = STOPPED, reason

    def fail(self, reason: str) -> None:
        self.phase, self.reason = ERROR, reason

    def on_servo_status(self, code: int) -> None:
        if self.phase in MOVING and servo_status.is_halt(code):
            self.stop(servo_status.text(code))

    def on_lock_check(self, state: str) -> None:
        if self.phase in STREAMING and state in LOCK_STOPS:
            self.stop(LOCK_REASONS[state])

    def on_gate(self, armed: bool, last_bridge_status_age_s: float) -> None:
        if self.phase not in STREAMING:
            return
        if not armed:
            self.stop('disarmed on the dashboard')
        elif last_bridge_status_age_s > BRIDGE_STALE_S:
            self.stop('Slicer bridge not responding')


class SettleCounter:
    """A waypoint has settled once the ramp has ended and the errors stayed within tolerance
    for `cycles` consecutive control ticks."""

    def __init__(self, cycles: int):
        self.cycles = int(cycles)
        self._count = 0

    def reset(self) -> None:
        self._count = 0

    def update(self, ramp_done: bool, pos_mm: float, ang_deg: float, tol_mm: float, tol_deg: float) -> bool:
        if ramp_done and pos_mm <= tol_mm and ang_deg <= tol_deg:
            self._count += 1
        else:
            self._count = 0
        return self._count >= self.cycles
