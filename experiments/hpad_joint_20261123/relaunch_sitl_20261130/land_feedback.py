"""Use PX4's simulator cadence for land status plus a separate wall liveness cap."""
from dataclasses import dataclass
import math

LAND_SIM_AGE_S = 1.6
LAND_WALL_CAP_S = 2.8
AIR_ROUTE_WALL_CAP_S = 3.8
CLOCK_WALL_CAP_S = .20
MAX_INITIAL_TRANSPORT_AGE_S = .30


@dataclass(frozen=True)
class LandFeedback:
    landed: bool
    contact: bool
    freefall: bool
    source_us: int
    received_sim_s: float
    received_wall_s: float
    sim_epoch: int


class LandLease:
    def __init__(self):
        self.item = None

    def ingest(self, value, *, wall_minus_publish_s):
        if not (type(value.source_us) is int and value.source_us>0
                and all(map(math.isfinite,(value.received_sim_s,value.received_wall_s,wall_minus_publish_s)))
                and -.05 <= wall_minus_publish_s <= MAX_INITIAL_TRANSPORT_AGE_S):
            return False
        if self.item is not None and (value.source_us<=self.item.source_us
                or value.sim_epoch<self.item.sim_epoch
                or value.received_wall_s<self.item.received_wall_s
                or (value.sim_epoch==self.item.sim_epoch and value.received_sim_s<self.item.received_sim_s)):
            return False
        self.item=value
        return True

    def current(self, *, now_sim_s, now_wall_s, clock_received_wall_s, sim_epoch, route_in_flight=False):
        item=self.item
        wall_limit=AIR_ROUTE_WALL_CAP_S if route_in_flight and item and not (item.contact or item.landed) else LAND_WALL_CAP_S
        if (item is None or item.sim_epoch!=sim_epoch
                or not 0 <= now_wall_s-clock_received_wall_s <= CLOCK_WALL_CAP_S
                or not 0 <= now_wall_s-item.received_wall_s <= wall_limit
                or not 0 <= now_sim_s-item.received_sim_s <= LAND_SIM_AGE_S):
            return None
        return item


def ground_stationary(land, report, velocity):
    """Combine qualified PX4 contact with low thrust and sustained low speed.

    PX4's at_rest bit tracks raw IMU vibration independently from its motion
    flags. Ground contact plus all three nonmovement flags and valid local
    velocity are required here; callers also enforce a site and time window.
    """
    return bool(land and report and land.source_us == report.timestamp
                and land.contact and land.landed and not land.freefall
                and report.has_low_throttle
                and not (report.vertical_movement or report.horizontal_movement
                         or report.rotational_movement)
                and len(velocity) == 3 and all(map(math.isfinite, velocity))
                and math.hypot(*velocity) <= .08)
