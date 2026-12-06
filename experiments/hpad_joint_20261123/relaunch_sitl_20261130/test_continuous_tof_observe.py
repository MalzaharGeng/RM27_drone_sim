"""Verify the candidate world adds a sensor without changing the airframe."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET

from stage2.continuous_tof_observe import SENSOR, TOPIC, make_world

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
