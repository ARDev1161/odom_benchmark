"""Offline brake context for short-onset events. Never changes an event label."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Brake:
    applied_s: float
    arrived_s: float
    previous_mps: float
    requested_mps: float

    def __post_init__(self):
        if (not all(isfinite(x) for x in (self.applied_s, self.arrived_s,
                                         self.previous_mps, self.requested_mps))
                or self.applied_s > self.arrived_s):
            raise ValueError("invalid command timestamps or speed")


def context(event, commands):
    """Annotate using only command telemetry received at or before the onset."""
    available = [c for c in commands if c.arrived_s <= event.start_s]
    if any(0 <= event.start_s - c.applied_s <= .035
           and abs(c.previous_mps) >= .3
           and abs(c.previous_mps) - abs(c.requested_mps) >= .3
           and c.previous_mps * c.requested_mps >= 0
           for c in available):
        return "recent_brake"
    # Lack of fresh telemetry cannot be treated as absence of braking.
    if any(0 <= event.start_s - c.applied_s <= .020 for c in available):
        return "no_observed_recent_brake"
    return "unknown"
