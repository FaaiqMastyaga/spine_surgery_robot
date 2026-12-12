"""MoveIt Servo's status codes (Humble moveit_servo StatusCode) in words."""

_TEXT = {
    -1: 'Servo status invalid',
    0: 'OK',
    1: 'Slowing down: approaching a singularity',
    2: 'Stopped: too close to a singularity',
    3: 'Slowing down: approaching a collision',
    4: 'Stopped: collision',
    5: 'Stopped: a joint is at its limit',
    6: 'Slowing down: leaving a singularity',
}
_HALTS = frozenset((2, 4, 5))


def text(code: int) -> str:
    return _TEXT.get(int(code), f'Servo status {int(code)}')


def is_halt(code: int) -> bool:
    """True for the codes at which Servo stops the arm."""
    return int(code) in _HALTS
