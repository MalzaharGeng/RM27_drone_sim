from pathlib import Path
import math
import unittest

from f04_outbound_route import Route


class OptimizedRouteTests(unittest.TestCase):
    def test_certified_route_uses_bounded_diagonal_targets_and_stops(self):
        r=Route.read(Path(__file__).parent/"evidence/direct_f04_diagonal_20261202/route.json")
        self.assertTrue(any(a.start[2]!=a.end[2] and a.start[:2]!=a.end[:2] for a in r.legs))
        for leg in r.legs:
            p,s=leg.start,0.
            for _ in range(4000):
                p,v,s=r.advance(p,leg.end,s,.025)
                self.assertTrue(leg.contains(p))
                self.assertLessEqual(math.hypot(*v[:2]),r.xy_speed+1e-9)
                self.assertLessEqual(abs(v[2]),r.z_speed+1e-9)
                if p==leg.end:
                    break
            self.assertEqual(p,leg.end)
            self.assertEqual(v,(0.,0.,0.))
        self.assertLess(math.dist(r.hover,r.plate),.60)
        self.assertEqual(r.dwell,5.)
