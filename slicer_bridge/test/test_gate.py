"""Contracts for slicer_bridge.gate: the arm state."""
from slicer_bridge.gate import Gate


def connected_gate(now=0.0):
    g = Gate()
    g.on_message(now)
    return g


def test_starts_disarmed_and_disconnected():
    g = Gate()
    assert (g.armed, g.connected) == (False, False)


def test_gate_refuses_arming_when_robot_not_ok():
    g = connected_gate()
    assert g.set_armed(True, robot_ok=False) == 'robot not ready: enable it and clear faults'
    assert g.armed is False


def test_gate_refuses_arming_without_slicer():
    g = Gate()
    assert g.set_armed(True, robot_ok=True) == 'no Slicer connected'
    assert g.armed is False


def test_arm_and_disarm():
    g = connected_gate()
    assert g.set_armed(True, robot_ok=True) is None
    assert g.armed is True
    assert g.set_armed(False, robot_ok=False) is None
    assert g.armed is False


def test_gate_disarms_on_fault_disable_disconnect_and_timeout():
    for event in ('fault', 'disable', 'disconnect', 'timeout'):
        g = connected_gate()
        g.set_armed(True, robot_ok=True)
        if event == 'fault':
            g.on_robot(enabled=True, faulted=True)
        elif event == 'disable':
            g.on_robot(enabled=False, faulted=False)
        elif event == 'disconnect':
            g.on_disconnect()
        else:
            assert g.tick(now=5.0, timeout_s=2.0) is True
        assert g.armed is False, event
    g = connected_gate()
    g.set_armed(True, robot_ok=True)
    g.on_robot(enabled=True, faulted=False)
    assert g.armed is True


def test_gate_timeout_only_once():
    g = connected_gate(now=0.0)
    assert g.tick(now=1.0, timeout_s=2.0) is False
    assert g.tick(now=2.5, timeout_s=2.0) is True
    assert g.connected is False
    assert g.tick(now=3.0, timeout_s=2.0) is False
    g.on_message(now=4.0)
    assert g.connected is True
    assert g.tick(now=4.5, timeout_s=2.0) is False
