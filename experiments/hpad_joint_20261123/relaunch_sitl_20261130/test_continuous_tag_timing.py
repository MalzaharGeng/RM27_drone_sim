import math
import unittest

import numpy as np

from stage2.continuous_tag_timing import WAIT_US, match_attitude


def yaw(degrees):
    a=math.radians(degrees)
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


class DownTagTimingTests(unittest.TestCase):
    def test_late_sample_bounds_the_exposure_and_interpolates_on_so3(self):
        # First of the failed exposures from the descent log.
        exposure=1_000_000
        before=(exposure-39_863,yaw(178.),1)
        after=(exposure+10_816,yaw(-178.),1)
        self.assertIsNone(match_attitude(exposure,[before],epoch=1,waited_us=0))
        match=match_attitude(exposure,[after,before],epoch=1,waited_us=2_126)
        self.assertEqual((match.method,match.bracket_us),("interpolated",(-39_863,10_816)))
        stamp,r,epoch=match.sample
        self.assertEqual((stamp,epoch),(exposure,1))
        np.testing.assert_allclose(r,yaw(178.+4.*39_863/50_679),atol=1e-10)

    def test_at_deadline_legacy_nearest_limit_still_applies(self):
        t=1_000_000
        self.assertIsNone(match_attitude(t,[(t-5_000,yaw(0),1)],epoch=1,waited_us=WAIT_US-1))
        good=match_attitude(t,[(t+20_000,yaw(2),1)],epoch=1,waited_us=WAIT_US)
        self.assertEqual(good.method,"nearest")
        for samples in ([],[(t-20_001,yaw(0),1)],[(t-40_000,yaw(0),1),(t+40_000,yaw(0),1)]):
            self.assertIsNone(match_attitude(t,samples,epoch=1,waited_us=WAIT_US).sample)

    def test_no_interpolation_through_reset_or_attitude_jump(self):
        t=1_000_000
        before=(t-5_000,yaw(0),1)
        for after,method in (((t+5_000,yaw(0),2),"wrong_epoch"),
                             ((t+5_000,yaw(9),1),"attitude_discontinuity")):
            match=match_attitude(t,[before,after],epoch=1,waited_us=WAIT_US)
            self.assertIsNone(match.sample)
            self.assertEqual(match.method,method)
