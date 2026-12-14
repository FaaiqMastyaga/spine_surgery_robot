"""Contracts for slicer_bridge.drb_file."""
import hashlib

from slicer_bridge import drb_file


def test_drb_check_match_mismatch_missing(tmp_path):
    f = tmp_path / 'drb.aimtool'
    f.write_bytes(b'drb\nT\n4\n')
    sha = hashlib.sha256(f.read_bytes()).hexdigest()
    assert drb_file.sha256_of(f) == sha
    assert drb_file.check(tmp_path, 'drb', sha) is None
    assert drb_file.check(tmp_path, 'drb', sha.upper()) is None
    assert drb_file.check(tmp_path, 'drb', '0' * 64) == \
        "DRB file differs from Slicer's drb: copy it to the ROS PC"
    assert drb_file.check(tmp_path, 'drb', sha) == f"ROS has no drb.aimtool in {tmp_path}"


def test_drb_check_refuses_path_in_tool_id(tmp_path):
    assert drb_file.check(tmp_path, '../secret', '0' * 64) == "ROS has no ../secret.aimtool in " + str(tmp_path)
