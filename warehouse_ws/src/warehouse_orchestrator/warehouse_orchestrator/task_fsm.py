"""Task lifecycle as a pure transition table.

The task phase is business state. A robot's physical and control state is
tracked separately, so a stopped robot can still own a tote and a task can
wait for a station while its robot is parked.
"""
from __future__ import annotations

RELEASED = "RELEASED"
ASSIGNED = "ASSIGNED"
TO_PICKUP = "TO_PICKUP"
PICKUP_QUEUE = "PICKUP_QUEUE"
PICKING = "PICKING"
CARRYING = "CARRYING"
TO_DROPOFF = "TO_DROPOFF"
DROPOFF_QUEUE = "DROPOFF_QUEUE"
DROPPING = "DROPPING"
COMPLETED = "COMPLETED"
RECOVERING = "RECOVERING"
FAILED = "FAILED"
CANCELED = "CANCELED"

TERMINAL = frozenset((COMPLETED, FAILED, CANCELED))
TRAVEL = frozenset((TO_PICKUP, TO_DROPOFF))
LOADED = frozenset((CARRYING, TO_DROPOFF, DROPOFF_QUEUE, DROPPING))

_END = (FAILED, CANCELED)
LEGAL = {
    RELEASED: (ASSIGNED,) + _END,
    ASSIGNED: (TO_PICKUP, RECOVERING) + _END,
    TO_PICKUP: (PICKUP_QUEUE, RECOVERING) + _END,
    PICKUP_QUEUE: (PICKING,) + _END,
    PICKING: (CARRYING, FAILED),
    CARRYING: (TO_DROPOFF,) + _END,
    TO_DROPOFF: (DROPOFF_QUEUE, RECOVERING) + _END,
    # a queued drop may divert to another eligible station
    DROPOFF_QUEUE: (DROPPING, TO_DROPOFF) + _END,
    DROPPING: (COMPLETED, FAILED),
    RECOVERING: (TO_PICKUP, TO_DROPOFF) + _END,
    COMPLETED: (),
    FAILED: (),
    CANCELED: (),
}


class IllegalTransition(Exception):
    pass


def is_legal(current: str, new: str) -> bool:
    return new in LEGAL.get(current, ())


def transition(current: str, new: str) -> str:
    """Return the new state or raise; never mutates anything."""
    if not is_legal(current, new):
        raise IllegalTransition("%s -> %s" % (current, new))
    return new
