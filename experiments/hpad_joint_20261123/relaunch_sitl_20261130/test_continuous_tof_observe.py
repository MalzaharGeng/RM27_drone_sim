"""Verify the candidate world adds a sensor without changing the airframe."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from xml.etree import ElementTree as ET

from stage2.continuous_tof_observe import SENSOR, TOPIC, center_range, make_world

HERE = Path(__file__).resolve().parent
WORLD = HERE.parent / "hangar_front_tag/rm27_hangar_front_tag.sdf"
MODEL = HERE.parents[2] / "rm27_sim/models/drone_harrier/model.sdf"


class TofWorldTest(unittest.TestCase):
    def test_only_the_passive_sensor_is_added(self):
        with TemporaryDirectory() as temp:
            out = Path(temp) / "world.sdf"
            make_world(WORLD, MODEL, out)
            changed = ET.parse(out).find("world")
            original = ET.parse(WORLD).find("world")
            vehicle = changed.find("model[@name='Drone-Harrier']")
            include = next(e for e in original.findall("include") if e.findtext("name") == "Drone-Harrier")
            self.assertEqual(vehicle.findtext("pose"), include.findtext("pose"))
            slot = list(changed).index(vehicle)
            changed.remove(vehicle)
            changed.insert(slot, include)
            self.assertEqual(ET.tostring(changed), ET.tostring(original))
            base = vehicle.find("link[@name='base_link']")
            sensor = base.find(f"sensor[@name='{SENSOR}']")
            self.assertEqual(sensor.findtext("topic"), TOPIC)
            base.remove(sensor)
            vehicle.remove(vehicle.find("pose"))
            vehicle.set("name", "drone_harrier")
            self.assertEqual(ET.tostring(vehicle), ET.tostring(ET.parse(MODEL).find("model")))


    def test_ogre_world_preserves_airframe_and_uses_nondegenerate_optics(self):
        with TemporaryDirectory() as temp:
            old, new = (Path(temp) / name for name in ("legacy.sdf", "ogre.sdf"))
            make_world(WORLD, MODEL, old)
            make_world(WORLD, MODEL, new, engine="ogre")
            sensor_path=f".//sensor[@name='{SENSOR}']"
            legacy, ogre = (ET.parse(p).find(sensor_path) for p in (old,new))
            self.assertEqual(legacy.findtext("pose"),ogre.findtext("pose"))
            self.assertEqual(legacy.findtext("ray/range/min"),ogre.findtext("ray/range/min"))
            for axis in ("horizontal","vertical"):
                scan=ogre.find(f"ray/scan/{axis}")
                self.assertEqual(scan.findtext("samples"),"3")
                self.assertLess(float(scan.findtext("min_angle")),0.)
                self.assertEqual(float(scan.findtext("min_angle")),-float(scan.findtext("max_angle")))

    def test_center_range_does_not_substitute_off_axis_echo(self):
        self.assertEqual(center_range(SimpleNamespace(ranges=[.42])),.42)
        rays=SimpleNamespace(ranges=[.24]*4+[.42]+[.24]*4,count=3,vertical_count=3)
        self.assertEqual(center_range(rays),.42)
        rays.ranges[4]=math.inf
        self.assertTrue(math.isinf(center_range(rays)))
        rays.count=9
        self.assertTrue(math.isnan(center_range(rays)))
