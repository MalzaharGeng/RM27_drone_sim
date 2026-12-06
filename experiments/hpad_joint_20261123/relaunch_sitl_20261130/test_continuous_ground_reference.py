import unittest

from stage2.continuous_ground_reference import BoardAnchor, compatible_reset, matches_anchor
from stage2.continuous_window import GroundWindow


class GroundReferenceTests(unittest.TestCase):
    old = ((3,2,1,3,2),("vio",0,2,0,0),0)
    new = ((3,3,1,4,3),("vio",0,2,0,0),0)
    anchor = BoardAnchor((.49,11.74,1.71),1.6,101320.,old)

    def test_only_ground_vertical_or_velocity_counters_qualify(self):
        self.assertTrue(compatible_reset(self.old,self.new))
        for epoch in (
            self.old, (), ((4,3,1,4,3),self.old[1],0),
            ((3,3,2,4,3),self.old[1],0),
            (self.new[0],("another",0,2,0,0),0),
            (self.new[0],self.old[1],1),
        ):
            self.assertFalse(compatible_reset(self.old,epoch),epoch)

    def test_cannot_accept_moving_reference_or_take_stale_pressure(self):
        good=dict(local=(.49,11.74,1.72),vision=(.49,11.74,1.71),heading=1.60,
                  pressure_pa=101321.,pressure_difference_m=-.08)
        self.assertTrue(matches_anchor(self.anchor,**good))
        for bad in (
            dict(local=(.49,11.74,-.62)),dict(vision=(.69,11.74,1.71)),
            dict(local=(.49,11.74,1.775)),dict(heading=1.80),
            dict(pressure_pa=None),dict(pressure_difference_m=.35),
        ):
            self.assertFalse(matches_anchor(self.anchor,**(good|bad)),bad)

    def test_recovery_window_does_not_rearm_on_duplicate_or_single_good_frame(self):
        w=GroundWindow()
        for stamp in [100_001]*30:
            self.assertFalse(w.update(stamp,valid=True,contrary=False,boundary=1))
        for i in range(1,21):
            ok=w.update(i*80_000+100_001,valid=True,contrary=False,boundary=1)
            self.assertEqual(ok,i>=19)
        self.assertFalse(w.update(1_800_000,valid=False,contrary=True,boundary=1))
        self.assertFalse(w.update(1_810_000,valid=True,contrary=False,boundary=1))
