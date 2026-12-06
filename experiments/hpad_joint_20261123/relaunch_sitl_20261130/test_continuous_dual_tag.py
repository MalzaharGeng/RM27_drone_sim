import math
import unittest
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from stage2.continuous_tag_geometry import BASELINE, CORNERS, REAR_AXES, REAR_CENTER, rear_stereo
from stage2.continuous_tag_guide import FrontGuide, touchdown_setpoint


class DualTagTest(unittest.TestCase):
    def test_return_sign_uses_the_reverse_face_and_both_cameras(self):
        k=np.array([[470.87,0,480.],[0,470.87,360.],[0,0,1.]])
        # Optical right, down and forward axes in the vehicle FLU frame.
        r=np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
        arm=np.array([.0485,.025,-.0057])
        yaw=math.pi+.085
        c,s=math.cos(yaw),math.sin(yaw)
        attitude=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
        # Actual surveyed approach corridor, body east of the rear sign.
        body=np.array([15.36,6.91,3.0])
        # Derive the expected landmark separately from the frozen world.
        world=Path(__file__).resolve().parent.parent/"hangar_front_tag/rm27_hangar_front_tag.sdf"
        tags=ElementTree.parse(world).find(".//model[@name='rm27_hangar_apriltags']")
        model=np.array([float(x) for x in tags.findtext("pose").split()])
        sign=np.array([float(x) for x in tags.findtext("link[@name='upright_sign_tag_rear']/pose").split()])
        center=model[:3]+sign[:3]
        cx,sx=math.cos(sign[3]),math.sin(sign[3])
        cz,sz=math.cos(sign[5]),math.sin(sign[5])
        axes=np.array([[cz,-sz,0.],[sz,cz,0.],[0.,0.,1.]])@np.array(
            [[1.,0.,0.],[0.,cx,-sx],[0.,sx,cx]])
        np.testing.assert_allclose(REAR_CENTER,center,atol=1e-8)
        np.testing.assert_allclose(REAR_AXES,axes,atol=1e-8)
        points=center+CORNERS@axes.T
        optical=(points-body-attitude@arm)@(attitude@r)
        def project(p):
            return (p@k.T)[:,:2]/p[:,2:3]
        left,right=project(optical),project(optical-BASELINE)
        estimate,residual=rear_stereo(left,right,k,r,arm,attitude)
        np.testing.assert_allclose(estimate,body,atol=1e-8)
        self.assertLess(max(residual),1e-6)
        self.assertIsNone(rear_stereo(right,left,k,r,arm,attitude))
        self.assertIsNone(rear_stereo(left,right+[0.,3.],k,r,arm,attitude))

    def test_fresh_distinct_frames_are_needed_to_change_the_approach(self):
        guide=FrontGuide()
        reference=(16.,6.9,3.)
        velocity=(-.3,0.,0.)
        for _ in range(10):
            self.assertEqual(guide.step(dict(exposure_us=1_000_000,xyz=(16.08,6.85,3.)),
                sim_us=1_010_000,local_enu=reference,velocity_enu=velocity,dt=.04),
                ((0.,0.),None))
        for t in (1_100_000,1_200_000,1_300_000):
            correction,used=guide.step(dict(exposure_us=t,xyz=(16.08,6.85,3.)),
                sim_us=t+10_000,local_enu=reference,velocity_enu=velocity,dt=.04)
        self.assertEqual(used,1_300_000)
        self.assertGreater(correction[0],0.)
        self.assertLessEqual(math.hypot(*correction),.13*.04+1e-10)
        self.assertEqual(guide.step(dict(exposure_us=1_300_000,xyz=reference),
            sim_us=1_580_000,local_enu=reference,velocity_enu=velocity,dt=.04),(correction,None))

    def test_body_not_optical_center_is_the_touchdown_target(self):
        # Exactly over the nominal camera-centered position while facing West.
        result=touchdown_setpoint((2.,3.),(13.168631,7.032968),(13.116631,7.032968))
        np.testing.assert_allclose(result,(1.948,3.))
        self.assertAlmostEqual(math.dist(touchdown_setpoint((0.,0.),(1.,1.),(0.,0.)),(0.,0.)),.06)


class FrontStationaryHandoffTest(unittest.TestCase):
    def setUp(self):
        from f04_outbound_route import Leg
        self.envelope=Leg((17.4,7.154,3.),(13.78,6.72,3.),.30,.17)
        self.guide=FrontGuide()
        self.local=(15.36,6.865,3.)
        self.pose=(15.011,6.664,2.935)

    def tick(self, i, **flags):
        stamp=1_000_000+i*40_000
        # Camera records a new exposure only every other control tick.
        exposure=1_000_000+(i//2)*80_000
        row=dict(exposure_us=exposure,xyz=self.pose,epoch=1,origin=(13.11,7.03,1.95),
                 margin=180.,stereo_residual_px=(.11,.13))
        row.update(flags.pop("row",{}))
        return self.guide.stationary(row,sim_us=stamp,local_enu=self.local,dt=.04,
            agrees=flags.get("agrees",True), velocity_enu=flags.get("velocity_enu",(0.,0.,0.)),
            envelope=self.envelope)

    def test_stable_round27_size_drift_can_register_without_changing_hover_target(self):
        desired=tuple(a-b for a,b in zip(self.pose[:2],self.local[:2]))
        self.assertGreater(math.hypot(*desired),.25)
        for i in range(100):
            before=self.guide.offset
            used=self.tick(i)
            self.assertLessEqual(math.dist(before,self.guide.offset),.32*.04+1e-9)
            if used is not None:
                break
        self.assertIsNotNone(used)
        self.assertTrue(self.guide.engaged)
        self.assertLess(math.dist(self.guide.offset,desired),.025)
        # Later loss of view cannot roll back the stationary correction.
        held=self.guide.offset
        self.assertEqual(self.guide.step(None,sim_us=5_000_000,local_enu=self.local,
                                        velocity_enu=(0.,0.,0.),dt=.04),(held,None))

    def test_rejects_stale_moving_unstable_or_outside_envelope(self):
        for problem in ("stale","moving","unstable","outside","weak","source","identity"):
            with self.subTest(problem=problem):
                self.guide=FrontGuide()
                for i in range(95):
                    flags={}
                    if problem=="stale":
                        flags["row"]={"exposure_us":1_000_000}
                    elif problem=="moving":
                        flags["velocity_enu"]=(.12,0.,0.)
                    elif problem=="unstable":
                        flags["row"]={"xyz":(self.pose[0]+(.08 if i//2%2 else -.08),*self.pose[1:])}
                    elif problem=="outside":
                        flags["row"]={"xyz":(self.pose[0],6.52,self.pose[2])}
                    elif problem=="weak":
                        flags["row"]={"stereo_residual_px":(.09,.69)}
                    elif problem=="source":
                        flags["agrees"]=False
                    elif problem=="identity":
                        flags["row"]={"epoch":1+i//2}
                    self.assertIsNone(self.tick(i,**flags))
                self.assertFalse(self.guide.engaged)
                self.assertEqual(self.guide.offset,(0.,0.))
