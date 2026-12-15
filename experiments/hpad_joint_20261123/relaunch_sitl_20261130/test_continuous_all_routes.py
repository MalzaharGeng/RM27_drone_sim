import json
import math
from pathlib import Path
import unittest

from f04_cruise3 import CruiseLeg, CruiseRoute, digest
from stage2.continuous_all_routes import (
    can_join, climb_ramp, inbound, outbound, yaw_cap,
)
from stage2.continuous_route40_speed import route40_speed
from stage2.continuous_turn_recovery import TurnDecision

HERE = Path(__file__).resolve().parent
STAGE = HERE / "stage2"
REFERENCE = HERE / "evidence/direct_f04_stage2_review_20261203/return_board_height_geometry.json"


class CombinedRouteTest(unittest.TestCase):
    def test_frozen_route_matches_static_sweep_and_preserves_both_terminal_legs(self):
        old = CruiseRoute.read().legs
        legs, join = outbound(tuple(route40_speed(leg, "outbound") for leg in old))
        self.assertEqual(legs[-2:], old[-2:])
        self.assertEqual(legs[2].end, join.start)
        self.assertEqual(join.end, legs[3].start)
        ref = json.loads(REFERENCE.read_text())
        original_return = tuple(CruiseLeg(tuple(a), tuple(b), w[0] - .055, max(.06, w[2] - .055),
                                         name, .35, .20, .26, 0., .13)
                                for name in ("leave_board", "climb_corridor", "west_cruise",
                                             "south_corridor", "pad_corner", "pad_top")
                                for a, b, w in (ref["segments_enu"][name],))
        ret = inbound(tuple(route40_speed(leg, "return") for leg in original_return))
        self.assertEqual(ret[4:], original_return[3:])
        self.assertEqual(ret[1].end, ret[2].start)
        self.assertEqual(ret[2].end, ret[3].start)

        certificate = json.loads((STAGE / "continuous_all_routes_geometry.json").read_text())
        self.assertEqual(certificate["reference_sha256"], digest(REFERENCE))
        for script, sha in certificate["code_sha256"].items():
            self.assertEqual(sha, digest(STAGE / script))
        expected = {leg.name: [list(leg.start), list(leg.end), leg.limit, leg.vertical_limit]
                    for leg in (*legs[:3], join, legs[3], *ret[1:4])}
        self.assertEqual(certificate["cases"], expected)
        self.assertEqual(set(certificate["mesh_hits"]), set(expected))
        self.assertFalse(any(certificate["mesh_hits"].values()))
        self.assertGreaterEqual(min(certificate["terrain_min_gaps_m"].values()), .25)

    def test_connection_rejects_early_fast_or_outside_samples(self):
        legs, join = outbound(CruiseRoute.read().legs)
        leg = legs[2]
        x, y, z = join.start
        args = {"speed_cap": .28}
        self.assertTrue(can_join(leg, join, (x + .001, y, z), (.18, 0, 0), **args))
        self.assertFalse(can_join(leg, join, (x - .01, y, z), (.18, 0, 0), **args))
        self.assertFalse(can_join(leg, join, (x + .001, y, z), (.40, 0, 0), **args))
        self.assertFalse(can_join(leg, join, (x + .001, y, z + .06), (.18, 0, 0), **args))
        self.assertFalse(can_join(leg, join, (x + .001, y + .30, z), (.18, 0, 0), **args))

    def test_speed_falls_back_when_turn_margin_or_downward_flow_is_missing(self):
        def turn(room, camera, scale=1.):
            return TurnDecision("TRACK", braking_room_m=room, camera_speed_m_s=camera, yaw_rate_scale=scale)
        self.assertGreater(yaw_cap(turn(.07, .03), .019), .14)
        for state, drift in ((turn(.04, .03), .019), (turn(.07, None), .019),
                             (turn(.07, .09), .019), (turn(.07, .03, .6), .019),
                             (turn(.07, .03), .04)):
            self.assertEqual(yaw_cap(state, drift), .14)

    def test_climb_profile_stays_monotone_and_slows_on_final_approach(self):
        target = 1.21
        stamps = [i / 100 for i in range(801)]
        up = [climb_ramp(t, target) for t in stamps]
        self.assertEqual(up[0], 0.)
        self.assertAlmostEqual(up[-1], target)
        self.assertTrue(all(a <= b <= target for a, b in zip(up, up[1:])))
        self.assertTrue(all((b - a) <= .0022 + 1e-12 for a, b in zip(up, up[1:])
                            if a < .14 or a > target - .29))
        self.assertTrue(any(math.isclose(b - a, .0028) for a, b in zip(up, up[1:])))
