import unittest

import numpy as np

from audit_f04_stage1 import continuous, truth_hover
from f04_cruise3 import CruiseRoute


class Stage1AcceptanceTests(unittest.TestCase):
    def test_truth_dwell_requires_full_coverage_position_and_velocity(self):
        r=CruiseRoute.read()
        ts=np.linspace(7.98,13.02,253)
        p=np.tile(r.hover,(len(ts),1))
        v=np.zeros_like(p)
        qualifies,_=truth_hover(ts,p,v,8.,13.,r)
        self.assertTrue(qualifies)
        for mask in (np.r_[np.ones(40,dtype=bool),np.zeros(6,dtype=bool),np.ones(207,dtype=bool)],
                     ts<12.98):
            self.assertFalse(truth_hover(ts[mask],p[mask],v[mask],8.,13.,r)[0])
        v[100,2]=.101
        self.assertFalse(truth_hover(ts,p,v,8.,13.,r)[0])
        v[100,2]=0.
        p[100,2]+=.081
        self.assertFalse(truth_hover(ts,p,v,8.,13.,r)[0])

    def test_fusion_needs_valid_sample_at_window_start_and_no_dropout(self):
        f={"timestamp":np.array([500_000,1_000_000,2_000_000,3_000_000]),
           "pos":np.ones(4),"vel":np.ones(4),"hgt":np.ones(4)}
        self.assertTrue(continuous(f,1.2,3.5,("pos","vel","hgt"),1.08))
        self.assertFalse(continuous(f,.45,3.5,("pos","vel","hgt"),1.08))
        f["vel"][2]=0
        self.assertFalse(continuous(f,1.2,3.5,("pos","vel","hgt"),1.08))
