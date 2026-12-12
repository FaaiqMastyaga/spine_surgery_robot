#!/usr/bin/env bash
# Same-PC development only: make ROS's copy of the case DRB a symlink to Slicer's file, so the
# two can never differ. On the two-PC deployment, copy the file to the ROS PC instead.
#   link_slicer_drb.sh <case_drb_id>          e.g. link_slicer_drb.sh drb_globus
# TOOLS_DIR (default /home/dian/.aimooe/tools/surface_tracking) and SLICER_TOOLS override the dirs.
set -euo pipefail
id="${1:?usage: link_slicer_drb.sh <case_drb_id>}"
case "$id" in */*|*..*) echo "refused: '$id' is a tool id, not a path" >&2; exit 2 ;; esac
tools_dir="${TOOLS_DIR:-/home/dian/.aimooe/tools/surface_tracking}"
slicer_dir="${SLICER_TOOLS:-$HOME/slicer-extension/intraop-plan-extension/IntraopPlanner/Resources/AimToolsUser}"
target="$slicer_dir/$id.aimtool"
link="$tools_dir/$id.aimtool"
if [[ ! -f "$target" ]]; then
  echo "refused: Slicer has no $target (check the case DRB id on the Device page)" >&2
  exit 1
fi
mkdir -p "$tools_dir"
if [[ -e "$link" && ! -L "$link" ]]; then
  mv "$link" "$link.bak"
  echo "kept the old file as $link.bak"
fi
ln -sfn "$target" "$link"
echo "link:   $link"
echo "target: $target"
echo "sha256: $(sha256sum "$target" | cut -d' ' -f1)"
echo "restart the aimooe tracker so it loads the tool"
