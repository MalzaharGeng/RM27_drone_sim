import unittest

from stage2.continuous_feedback import ReturnPositionHold
from stage2.continuous_vio_guard import Continuity, Sample


class ContinuityTest(unittest.TestCase):
    def setUp(self):
        self.guard=Continuity()

    def step(self,t,offset=0.,*,epoch=0,active=True):
        q=Sample(round(t*1e6),epoch,(offset+.10*t,0.,0.),(.10,0.,0.))
        return self.guard.step(q,t,active=active)

    def test_filters_jump_and_requires_return_to_trusted_track(self):
        self.assertEqual(self.step(1.,active=False).action,"PASS")
        self.assertEqual(self.step(1.05).action,"PASS")
        jump=self.step(1.1,.309)
        self.assertEqual(jump.action,"HOLD")
        self.assertAlmostEqual(jump.residual_m,.309)
        self.assertEqual(self.step(1.15,.309).action,"HOLD")
        self.assertEqual(self.guard.base.stamp,1_050_000)
        for t in (1.20,1.25):
            self.assertEqual(self.step(t).action,"HOLD")
        self.assertEqual(self.step(1.30).reason,"original_reference_requalified")
        self.assertEqual(self.step(1.35).action,"PASS")

    def test_persistent_new_offset_or_epoch_does_not_rebase(self):
        self.step(1.,active=False)
        for i in range(1,14):
            self.assertEqual(self.step(1.+i*.05,.31).action,"HOLD")
        self.assertEqual(self.step(1.71,.31).action,"LOCKED")
        self.assertEqual(self.step(1.75).action,"LOCKED")
        two=Continuity()
        a=Sample(1_000_000,4,(0.,0.,0.),(0.,0.,0.))
        b=Sample(1_050_000,5,(0.,0.,0.),(0.,0.,0.))
        two.step(a,1.,active=False)
        self.assertEqual(two.step(b,1.05,active=True).reason,"reset_counter_changed")

    def test_return_hold_requires_distinct_agreeing_data_and_low_speed(self):
        gate=ReturnPositionHold()
        def step(t,stamp,ok=True,speed=.06):
            return gate.step(now=t,healthy=ok,sample_us=stamp,speed=speed)
        self.assertEqual(step(1.,1_000_000),"TRACK")
        self.assertEqual(step(1.05,1_050_000,False),"HOLD")
        self.assertEqual(step(1.10,1_100_000),"HOLD")
        self.assertEqual(step(1.20,1_100_000),"HOLD")
        self.assertEqual(step(1.25,1_250_000),"HOLD")
        self.assertEqual(step(1.30,1_300_000),"HOLD")
        self.assertEqual(step(1.35,1_350_000,speed=.17),"HOLD")
        self.assertEqual(step(1.40,1_400_000),"RESUME")
        self.assertEqual(step(1.45,1_450_000),"TRACK")
        self.assertEqual(step(1.50,1_500_000,False),"HOLD")
        self.assertEqual(step(2.26,None,False),"STOP")
