import unittest
from dataclasses import replace

from offboard_lease import AuthorityFeedback, OffboardLease


class LeaseTests(unittest.TestCase):
    def setUp(self):
        self.lease=OffboardLease(after_sample_us=200,reference=(4,7))
        self.f=AuthorityFeedback(0,.03,2,False,False,(4,7),True,201)

    def reach_request(self):
        for i in range(12):
            self.assertEqual(self.lease.update(replace(self.f,now_s=i/10),neutral_published=True),
                             "PRESTREAM_NEUTRAL")
        self.assertEqual(self.lease.update(replace(self.f,now_s=1.2),neutral_published=True),
                         "REQUEST_OFFBOARD")

    def test_requires_fresh_ack_and_actual_nav_state_before_arming_checks(self):
        self.lease.on_mode_ack(accepting=True,received_s=.0)
        self.reach_request()
        after=replace(self.f,now_s=1.3,nav_state=14)
        self.assertEqual(self.lease.update(after,neutral_published=True),"PRESTREAM_NEUTRAL")
        self.lease.on_mode_ack(accepting=True,received_s=1.31)
        self.assertEqual(self.lease.update(replace(after,now_s=1.4),neutral_published=True),
                         "ALLOW_ARM_CHECKS")
        self.assertEqual(self.lease.update(replace(after,now_s=1.5,nav_state=2),neutral_published=True),
                         "RELEASE")

    def test_old_epoch_denial_and_past_frames_fail_closed(self):
        self.assertEqual(self.lease.update(replace(self.f,sample_us=200),neutral_published=True),"RELEASE")
        self.setUp()
        self.reach_request()
        self.lease.on_mode_ack(accepting=False,received_s=1.25)
        self.assertEqual(self.lease.update(replace(self.f,now_s=1.3,nav_state=14),neutral_published=True),
                         "RELEASE")
        self.assertEqual(self.lease.reason,"px4_denied_offboard")
        self.setUp()
        self.assertEqual(self.lease.update(replace(self.f,reference=(4,8)),neutral_published=False),
                         "RELEASE")


if __name__ == "__main__":
    unittest.main()
