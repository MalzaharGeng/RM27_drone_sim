import math
from pathlib import Path
import tempfile
import unittest

from f04_cruise3 import CruiseRoute, digest


class Cruise3Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.route= CruiseRoute.read()

    def test_route_locks_exact_survey_and_manifest(self):
        r=self.route
        self.assertEqual(r.legs[3].end,(20.60116451401726,7.537688615985134,3.))
        self.assertAlmostEqual(sum(math.dist(l.start[:2],l.end[:2]) for l in r.legs[:4]),7.8)
        self.assertLess(r.legs[1].end[1],r.legs[1].start[1])
        self.assertEqual(r.legs[2].start[1],r.legs[2].end[1])
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory)
            CruiseRoute.read(directory=d)
            self.assertEqual(CruiseRoute.read(directory=d,snapshot=True),r)
            for line in (d/"cruise3_route.sha256").read_text().splitlines():
                value,name=line.split(maxsplit=1)
                self.assertEqual(digest(d/name),value)
            with (d/"route_design.json").open("a") as f:
                f.write(" ")
            with self.assertRaisesRegex(ValueError, "survey changed"):
                CruiseRoute.read(directory=d,snapshot=True)

    def test_setpoint_trajectory_preserves_turns_and_slows_for_gate_and_hover(self):
        r=self.route
        goal=r.entry
        speed=0.
        for leg in r.legs:
            for _ in range(3000):
                previous=goal
                goal,v,speed=leg.advance(goal,speed,.017)
                self.assertTrue(leg.contains(goal))
                self.assertLessEqual(math.hypot(*v[:2]), leg.xy+1e-8)
                self.assertLessEqual(abs(v[2]),leg.z+1e-8)
                self.assertLessEqual(math.dist(goal[:2],previous[:2]),leg.xy*.017+1e-7)
                self.assertLessEqual(abs(goal[2]-previous[2]),leg.z*.017+1e-7)
                if goal==leg.end:
                    break
            else:
                self.fail(leg.name)
            self.assertAlmostEqual(speed,leg.exit_speed)
        self.assertEqual(goal,r.hover)
        self.assertEqual(speed,0.)

    def test_measured_speed_brakes_before_setpoint_reaches_bend(self):
        leg = self.route.legs[1]
        point = (leg.end[0], leg.end[1]+.10, leg.end[2])
        slow = leg.track(point,(0.,-.09,0.),.22,.025)
        fast = leg.track(point,(0.,-.24,0.),.22,.025)
        self.assertGreater(fast.stopping_distance,fast.remaining)
        self.assertLess(fast.speed,slow.speed)
        self.assertLessEqual(point[1]-fast.point[1],.05)
        for step in (slow,fast):
            executed = -(step.feedforward[1]+.95*(step.point[1]-point[1]))
            self.assertAlmostEqual(executed,step.speed)
        past = (leg.end[0],leg.end[1]-.015,leg.end[2])
        self.assertLess(leg.track(past,(0.,-.05,0.),.05,.025).speed,0.)

    def test_measured_tracker_continues_at_cruise_descent_and_stops_at_uncleared_gate(self):
        cruise,drop,terminal = self.route.legs[3:]
        v = (.455,.054,0.)
        carry = cruise.track(cruise.end,v,.45,.03,fly_through=True)
        self.assertGreater(carry.speed,.44)
        cleared = drop.track(drop.end,(.226,.027,-.058),.237,.03,fly_through=True)
        hold = drop.track(drop.end,(.226,.027,-.058),.237,.03,fly_through=False)
        self.assertAlmostEqual(cleared.speed*.970176,.23*.95,places=3)
        self.assertEqual(hold.speed,0.)
        final = terminal.track(terminal.end,(.03,.01,-.008),.025,.03)
        self.assertAlmostEqual(final.speed,0.)

    def test_uncleared_gate_stops_and_inventory_must_match(self):
        r=self.route
        gate=r.legs[4]
        goal,speed=gate.start,.46
        for i in range(1000):
            goal,_,speed=gate.advance(goal,speed,.02,end_speed=0.)
            if goal==gate.end:
                break
        self.assertEqual(goal,gate.end)
        self.assertEqual(speed,0.)
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory)
            self.assertFalse(r.site_clear(d))
            f=d/"scene_inventory.txt"
            f.write_text("\n".join(f"  - {n}" for n in [*r.config["static_model_names"],r.config["vehicle_model"]]))
            self.assertTrue(r.site_clear(d))
            f.write_text(f.read_text()+"\n  - mobile_robot")
            self.assertFalse(r.site_clear(d))
