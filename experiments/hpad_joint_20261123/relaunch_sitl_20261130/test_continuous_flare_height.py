import unittest

from stage2.continuous_flare_height import CheckoutSample, PadHeightAnchor, check_height


class FlareHeightTests(unittest.TestCase):
    def setUp(self):
        # Archived nested round 03 anchor and pressure window.
        self.anchor=PadHeightAnchor(-.068,101299.31795287297,.23918559358539437)
        self.sample=dict(local_down_m=-.30271935,vision_down_m=-.30,tag_up_m=.235,
                         pressure_pa=101298.23062116)

    def test_baro_only_outlier_no_longer_aborts_or_signals_contact(self):
        result=check_height(self.anchor,**self.sample)
        self.assertAlmostEqual(result.fused_m,.23471935)
        self.assertAlmostEqual(result.baro_m,.32972,places=4)
        self.assertEqual(result.baro_status,"disagrees")
        self.assertEqual(result.reason,"")
        self.assertFalse(result.near_contact)

    def test_tag_or_vision_inconsistency_holds(self):
        for change in (dict(vision_down_m=None),dict(vision_down_m=-.45),dict(tag_up_m=.09)):
            result=check_height(self.anchor,**(self.sample|change))
            self.assertTrue(result.reason)
            self.assertFalse(result.near_contact)

    def test_expected_tag_loss_uses_anchored_fused_height(self):
        state=dict(local_down_m=-.100,vision_down_m=-.107,tag_up_m=None,pressure_pa=None)
        result=check_height(self.anchor,**state)
        self.assertTrue(result.near_contact)
        gross=check_height(self.anchor,**(state|dict(pressure_pa=101294.)))
        self.assertEqual(gross.reason,"gross_pressure_disagreement_without_tag")
        self.assertFalse(gross.near_contact)

    def test_anchor_uses_paired_median(self):
        samples=[CheckoutSample(i,.22+i*.01,101300.+i,(0.,0.),-.30-i*.01) for i in range(7)]
        samples[0]=CheckoutSample(0,.4,101280.,(0.,0.),-.3)
        result=PadHeightAnchor.from_checkout(samples)
        self.assertAlmostEqual(result.contact_down_m,-.08)
        self.assertAlmostEqual(result.pressure_pa,101303.)
