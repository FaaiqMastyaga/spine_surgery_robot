"""
The dashboard's Slicer panel as plain values. Pure: no Qt, no ROS.

bridge: the last /slicer_bridge/status as a dict (t, connected, armed, last_segment,
        last_plan_stamp, reason), or None.
align:  the last /spine_align/status as a dict (t, phase, segment, position_error_mm,
        angle_error_deg, plan_moved_mm, servo_status, reason), or None.
t is when the dashboard received it; now is on the same clock. Older than STALE_S counts as absent.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

from spine_align import servo_status

STALE_S = 2.0


@dataclass(frozen=True)
class PanelModel:
    link_text: str
    plan_text: str
    phase_text: str
    warning: str
    armed: bool
    can_arm: bool
    servo_text: str


def _fresh(d: Optional[dict], now: float) -> Optional[dict]:
    return d if d is not None and now - d['t'] <= STALE_S else None


def _phase_text(a: Optional[dict]) -> str:
    if a is None:
        return 'No status from spine_align'
    text = a['phase'].capitalize()
    pos, ang = a['position_error_mm'], a['angle_error_deg']
    if a['phase'] != 'idle' and math.isfinite(pos) and math.isfinite(ang):
        text += f' · {pos:.1f} mm · {ang:.1f}°'
    return text


def model(bridge: Optional[dict], align: Optional[dict], now: float) -> PanelModel:
    b, a = _fresh(bridge, now), _fresh(align, now)
    connected = bool(b and b['connected'])
    if b and b['last_segment']:
        stamp = b['last_plan_stamp']
        when = time.strftime('%H:%M:%S', time.localtime(stamp)) if stamp else '?'
        plan_text = f"{b['last_segment']}, received {when}"
    else:
        plan_text = 'No plan'
    warning = (a['reason'] if a else '') or (b['reason'] if b else '')
    streaming = a is not None and a['phase'] not in ('idle', 'stopped', 'error')
    return PanelModel(
        link_text='● connected' if connected else '○ no Slicer',
        plan_text=plan_text,
        phase_text=_phase_text(a),
        warning=warning,
        armed=bool(b and b['armed']),
        can_arm=connected,
        servo_text=servo_status.text(a['servo_status']) if streaming else '',
    )
