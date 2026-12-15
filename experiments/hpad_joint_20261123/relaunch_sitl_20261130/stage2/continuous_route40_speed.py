"""Local SITL trial: change only three cruise speed setpoints."""
from dataclasses import replace

SPEEDS = {
    "outbound": {"descent_start": (.46, .66)},
    "return": {"climb_corridor": (.35, .44), "west_cruise": (.35, .54)},
}

def route40_speed(leg, direction):
    pair = SPEEDS[direction].get(leg.name)
    if pair is None:
        return leg
    old, trial = pair
    if leg.xy != old:
        raise ValueError(f"route40 cruise baseline changed: {leg.name}")
    # The original vertical cap, acceleration, stopping envelope, exit
    # speed, swept corridor and endpoint checks remain in charge.
    return replace(leg, xy=trial)
