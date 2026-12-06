from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest

from atlas_checkpoint import Reference, open_candidate, publish
from relaunch_readiness import Ground, Recovery, ground_action, lift_confirmed, readiness
from return_3m import AirborneReturn, Continuity, FlightSample, Leg, heading_error, heading_to_pad


class ReturnTests(unittest.TestCase):
    def test_general_hpad_heading_and_signed_displacement(self):
        leg = Leg((3., 4., -.9), (9., -4.))
        self.assertAlmostEqual(leg.yaw, math.atan2(-8, 6))
        for value, expected in zip(leg.target, (4.8, 1.6, -.9)):
            self.assertAlmostEqual(value, expected)
        self.assertTrue(leg.at_target(leg.target, leg.yaw, (.05, .02, .01)))
        for xyz in ((1.2, 6.4, -.9), (5.1, 2., -.9), (4.8, 1.6, -.5)):
            self.assertFalse(leg.at_target(xyz, leg.yaw, (0., 0., 0.)))
        self.assertFalse(leg.at_target(leg.target, leg.yaw, (0., .25, 0.)))
        self.assertFalse(leg.at_target(leg.target, leg.yaw+math.pi, (0., 0., 0.)))

    def test_already_aligned_near_pi_and_wrap(self):
        yaw = heading_to_pad((9, 0), (0, .01))
        self.assertAlmostEqual(heading_error(yaw, yaw), 0)
        self.assertLess(abs(heading_error(yaw, -math.pi+.01)), .02)
        self.assertAlmostEqual(abs(heading_error(0, math.pi)), math.pi)
        with self.assertRaises(ValueError):
            heading_to_pad((0, 0), (3, 0))

    def test_health_window_resets_on_epoch_gap_and_bad_samples(self):
        c = Continuity()
        for i in range(20):
            self.assertFalse(c.update(i/20, 1, True, 1))
        self.assertFalse(c.update(1., 2, True, 1))
        self.assertFalse(c.update(1.05, 2, False, 1))
        self.assertFalse(c.update(1.4, 2, True, 1))
        for i in range(1, 20):
            self.assertFalse(c.update(1.4+i/20, 2, True, 1))
        self.assertTrue(c.update(2.41, 2, True, 1))
        self.assertFalse(c.update(2.41, 2, True, 1))
        self.assertFalse(c.update(.1, 2, True, 1))


    def test_upright_and_armed_on_ground_does_not_start_yaw(self):
        sortie = AirborneReturn((10, 0), 0., (2, 3))
        ground = FlightSample(0., (2, 3), (0, 0, -1.2), (0, 0, 0), math.pi, 0.,
                              True, True, True, True, True, True)
        # Even a plausible altitude value is insufficient while in contact.
        for i in range(30):
            self.assertEqual(sortie.update(replace(ground, sim_s=i/20)), "RELAUNCH")
            self.assertIsNone(sortie.turn_target)
        moving = replace(ground, landed=False, ground_contact=False, velocity_ned_m_s=(0, 0, -.3))
        for i in range(30, 60):
            self.assertEqual(sortie.update(replace(moving, sim_s=i/20)), "RELAUNCH")
        airborne = replace(moving, velocity_ned_m_s=(0, 0, 0))
        for i in range(60, 90):
            self.assertEqual(sortie.update(replace(airborne, sim_s=i/20)), "RELAUNCH")
        self.assertEqual(sortie.update(replace(airborne, sim_s=4.5)), "FACE_HPAD")
        self.assertAlmostEqual(sortie.turn_target, 0.)
        self.assertIsNone(sortie.leg)
        # The measured drift during the turn is NOT counted as 3 m travel.
        turned = replace(airborne, ned_m=(.10, 0, -1.2), yaw_rad=0.)
        for i in range(91, 111):
            self.assertEqual(sortie.update(replace(turned, sim_s=i/20)), "FACE_HPAD")
        self.assertEqual(sortie.update(replace(turned, sim_s=5.55)), "RETURN_3M")
        self.assertEqual(sortie.leg.start_ned_m, (.10, 0., -1.2))
        self.assertAlmostEqual(sortie.leg.target[0], 3.10)
        target = replace(turned, ned_m=sortie.leg.target)
        for i in range(112, 152):
            self.assertEqual(sortie.update(replace(target, sim_s=i/20)), "RETURN_3M")
        self.assertEqual(sortie.update(replace(target, sim_s=7.6)), "HOLD_COMPLETE")

    def test_relaunch_timeout_cannot_be_mistaken_for_airborne(self):
        sortie = AirborneReturn((10, 0), 0., (2, 3))
        sample = FlightSample(0., (2, 3), (0, 0, -.00106), (0, 0, 0), math.pi, 0.,
                              True, False, False, True, True, True)
        # Matches the historical stuck case: disarm/arm sequence and PX4 land
        # state may change but actual climb does not follow simulated thrust.
        for i in range(281):
            self.assertEqual(sortie.update(replace(sample,sim_s=i/20)),"RELAUNCH")
            self.assertIsNone(sortie.turn_target)
        self.assertEqual(sortie.update(replace(sample,sim_s=14.05)),"ABORTED")
        self.assertEqual(sortie.reason,"relaunch_not_airborne_and_stable")

    def test_landing_or_clearance_loss_cancels_turn(self):
        sortie = AirborneReturn((10, 0), 0., (2, 3))
        airborne = FlightSample(0., (2, 3), (0, 0, -1.2), (0, 0, 0), math.pi, 0.,
                                True, False, False, True, True, True)
        for i in range(31):
            sortie.update(replace(airborne, sim_s=i/20))
        self.assertEqual(sortie.stage, "FACE_HPAD")
        self.assertEqual(sortie.update(replace(airborne, sim_s=1.55, ground_contact=True)), "ABORTED")
        self.assertIsNone(sortie.turn_target)


class GroundTests(unittest.TestCase):
    def test_unsafe_ground_cannot_authorize_relaunch(self):
        g = Ground(True, True, True, True, 1.0, .5, True, .2, .02)
        self.assertEqual(ground_action(g), "SKIP_FLIP")
        self.assertEqual(ground_action(replace(g, tilt_deg=22)), "INHIBIT_INTERMEDIATE_TILT")
        self.assertEqual(ground_action(replace(g, tilt_deg=90)), "FLIP_REQUIRED")
        self.assertEqual(ground_action(replace(g, tilt_deg=180)), "FLIP_REQUIRED")
        self.assertEqual(ground_action(replace(g, disarmed=False, tilt_deg=180)), "UNCONFIRMED")
        r = Recovery(g, True, True, True, True, (1,2), (1,2), 2000, 1000, .05,
                     True, True, True, True, True, True)
        self.assertEqual(readiness(r), "")
        for invalid in (dict(flip_reported_success=False), dict(ground=replace(g, motor_stopped=False)),
                        dict(map_loaded_and_relocalized=False), dict(actual_epoch=(3,2)), dict(pose_sample_us=1000),
                        dict(fused_pos_vel_hgt=False), dict(new_authority_observed=False),
                        dict(ascent_volume_verified=False)):
            self.assertTrue(readiness(replace(r, **invalid)))

    def test_armed_and_saturated_is_not_liftoff(self):
        self.assertFalse(lift_confirmed(1.5, 1.5, landed=False, vertical_speed_m_s=.0, cap_s=12, elapsed_s=9))
        self.assertFalse(lift_confirmed(1.5, .2, landed=True, vertical_speed_m_s=.0, cap_s=12, elapsed_s=9))
        self.assertFalse(lift_confirmed(1.5, .2, landed=False, vertical_speed_m_s=.0, cap_s=12, elapsed_s=13))
        self.assertTrue(lift_confirmed(1.5, .2, landed=False, vertical_speed_m_s=.0, cap_s=12, elapsed_s=9))


class AtlasTests(unittest.TestCase):
    def test_mismatch_missing_and_corrupt_map_do_not_replace_previous_version(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            raw = base/"original.osa"
            raw.write_bytes(b"fixture-not-a-real-atlas")
            ref = Reference("rm27", "board01", "run_b01", "a"*64, "b"*64, "c"*64, "d"*64,
                            13, 0, 2, 3500, (1, 2, 3), (1, 0, 0, 0))
            args = dict(site=ref.site, scene_sha256=ref.scene_sha256,
                        calibration_sha256=ref.calibration_sha256, vocabulary_sha256=ref.vocabulary_sha256)
            saved = dict(saved_map_id=13, keyframes=12, save_succeeded=True)
            version = publish(base/"store", raw, ref, **saved)
            archive, metadata = open_candidate(version, **args)
            self.assertEqual(metadata.map_id, ref.map_id)
            self.assertEqual(archive.read_bytes(), raw.read_bytes())
            with self.assertRaises(FileExistsError):
                publish(base/"store", raw, ref, **saved)
            with self.assertRaises(ValueError):
                open_candidate(version, **(args | {"calibration_sha256": "d"*64}))
            with self.assertRaises(ValueError):
                publish(base/"store", raw, replace(ref, version="board02"), **(saved | {"saved_map_id": 11}))
            archive.write_bytes(b"corrupt")
            with self.assertRaises(ValueError):
                open_candidate(version, **args)
            archive.unlink()
            with self.assertRaises(ValueError):
                open_candidate(version, **args)


if __name__ == "__main__":
    unittest.main()
