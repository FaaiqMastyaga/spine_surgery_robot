"""The arm gate: whether moves asked for by Slicer may run. Pure, no ROS.

Armed only on purpose (the dashboard's checkbox), only with a Slicer connected and the robot
enabled without faults. A robot fault or disable, a dropped link or a link that went quiet
disarms it, so arming again is always a deliberate act.
"""
from __future__ import annotations

from typing import Optional


class Gate:
    def __init__(self):
        self.armed = False
        self.connected = False
        self._last_message = None

    def on_message(self, now: float) -> None:
        self.connected = True
        self._last_message = now

    def tick(self, now: float, timeout_s: float) -> bool:
        """True exactly when the link has just gone quiet for timeout_s (disconnects, disarms)."""
        if self.connected and self._last_message is not None and now - self._last_message > timeout_s:
            self.on_disconnect()
            return True
        return False

    def set_armed(self, value: bool, robot_ok: bool) -> Optional[str]:
        if value and not self.connected:
            return 'no Slicer connected'
        if value and not robot_ok:
            return 'robot not ready: enable it and clear faults'
        self.armed = bool(value)
        return None

    def on_robot(self, enabled: bool, faulted: bool) -> None:
        if not enabled or faulted:
            self.armed = False

    def on_disconnect(self) -> None:
        self.connected = False
        self.armed = False
