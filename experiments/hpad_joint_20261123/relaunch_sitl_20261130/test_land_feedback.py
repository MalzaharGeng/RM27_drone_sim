import unittest
from dataclasses import replace
from types import SimpleNamespace

from land_feedback import LandFeedback, LandLease, ground_stationary


class LandFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.lease=LandLease()
        self.sample=LandFeedback(False,False,False,1000,70.88,2,3)
        self.assertTrue(self.lease.ingest(self.sample,wall_minus_publish_s=.033))

    def test_b03_sim_clock_not_false_stale_at_low_realtime_factor(self):
        message=self.lease.current(now_sim_s=71.856,now_wall_s=3.63,clock_received_wall_s=3.57,sim_epoch=3)
        self.assertIsNotNone(message)
        self.assertFalse(message.landed)

    def test_route_allows_slow_sim_cadence_without_admitting_stale_contact(self):
        clocks=dict(now_sim_s=71.864,now_wall_s=4.83,clock_received_wall_s=4.81,sim_epoch=3)
        self.assertIsNone(self.lease.current(**clocks))
        self.assertEqual(self.lease.current(**clocks,route_in_flight=True),self.sample)
        for wrong in ({"now_sim_s":72.49},{"clock_received_wall_s":4.60},
                      {"now_wall_s":5.81,"clock_received_wall_s":5.80}):
            self.assertIsNone(self.lease.current(**(clocks|wrong),route_in_flight=True))
        self.lease=LandLease()
        self.assertTrue(self.lease.ingest(replace(self.sample,contact=True),wall_minus_publish_s=.033))
        self.assertIsNone(self.lease.current(**clocks,route_in_flight=True))

    def test_broken_or_queued_stream_stays_stale(self):
        for settings in ({"now_sim_s":72.48}, {"now_wall_s":4.9,"clock_received_wall_s":4.9},
                         {"clock_received_wall_s":2.5}, {"sim_epoch":4}):
            ok=dict(now_sim_s=71.5,now_wall_s=3,clock_received_wall_s=2.98,sim_epoch=3)
            self.assertIsNone(self.lease.current(**(ok|settings)))
        self.assertFalse(self.lease.ingest(replace(self.sample,received_sim_s=71.1),wall_minus_publish_s=.033))
        self.assertFalse(self.lease.ingest(replace(self.sample,source_us=2000),wall_minus_publish_s=.32))


    def test_stationary_contact_without_vibration_rest_bit(self):
        landed=replace(self.sample,landed=True,contact=True)
        report=dict(timestamp=landed.source_us,at_rest=False,has_low_throttle=True,
                    horizontal_movement=False,vertical_movement=False,rotational_movement=False)
        self.assertTrue(ground_stationary(landed,SimpleNamespace(**report),(.003,.02,.01)))
        for wrong in ({"timestamp":1001},{"horizontal_movement":True},{"vertical_movement":True},
                      {"rotational_movement":True},{"has_low_throttle":False}):
            self.assertFalse(ground_stationary(landed,SimpleNamespace(**(report|wrong)),(0.,0.,0.)))
        for velocity in ((.1,0.,0.),(0.,float("nan"),0.)):
            self.assertFalse(ground_stationary(landed,SimpleNamespace(**report),velocity))
        self.assertFalse(ground_stationary(self.sample,SimpleNamespace(**report),(0.,0.,0.)))


if __name__=="__main__":
    unittest.main()
