"""Is ROS's copy of the case DRB's .aimtool the same file Slicer uses? (by SHA-256)"""
from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Optional


def sha256_of(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check(tools_dir: Path, drb_tool: str, sha256: str) -> Optional[str]:
    """None when <tools_dir>/<drb_tool>.aimtool has this hash, else the reason."""
    tools_dir = Path(tools_dir)
    path = tools_dir / f'{drb_tool}.aimtool'
    if '/' in drb_tool or '\\' in drb_tool or drb_tool.startswith('.') or not path.is_file():
        return f'ROS has no {drb_tool}.aimtool in {tools_dir}'
    if sha256_of(path) != sha256.lower():
        return f"DRB file differs from Slicer's {drb_tool}: copy it to the ROS PC"
    return None
