import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent/"stage2"))
from continuous_nested_tag import CODES, NestedTag
from continuous_down_pose import fit_down_square
from acceptance import DOWN_TAG_MAX_REPROJECTION_PX
from continuous_nested_world import rectangles

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"tag_bootstrap"))
from pose_geometry import DOWN, select, yaw_matrix


class NestedTagTests(unittest.TestCase):
    def test_handoff_requires_four_agreeing_exposures_and_rejects_reversal(self):
        nested=NestedTag(lambda *a,**k:None)
        def pose(layer,x):
            return SimpleNamespace(layer=layer,pose=SimpleNamespace(
                position=(x,0,1),rotation=np.eye(3)))
        outer=pose("outer",0.)
        inner=pose("inner",.01)
        other=pose("inner",.08)
        for t in (100_000,180_000,260_000):
            self.assertIs(nested.choose(t,outer,inner),outer)
        self.assertIs(nested.choose(340_000,outer,other),outer)
        for t in (420_000,500_000,580_000):
            self.assertIs(nested.choose(t,outer,inner),outer)
        self.assertIs(nested.choose(660_000,outer,inner),inner)
        self.assertIs(nested.choose(740_000,None,inner),inner)
        self.assertIsNone(nested.choose(820_000,outer,other))

    def test_near_frontal_corners_keep_agreement_without_relying_on_prior_yaw(self):
        k=np.array([[640.,0.,640.],[0.,640.,400.],[0.,0.,1.]])
        r=np.diag([-1.,-1.,1.]) @ cv2.Rodrigues(np.array([-.012,.019,0.]))[0]
        prior=yaw_matrix(.016) @ r
        rw,tw,rc,tc,_=DOWN
        target=tw+np.array([-.015,-.004,1.01])
        wc=r @ rc
        rvec=cv2.Rodrigues(wc.T @ rw)[0]
        tvec=wc.T @ (tw-target-r @ tc)
        rng=np.random.default_rng(63)
        nested=NestedTag(lambda *a,**k:None)
        old_disagreements=0
        for frame in range(8):
            fitted,visual_only=[],[]
            for layer,(_,size) in zip(("outer","inner"),CODES,strict=True):
                tag=(*DOWN[:4],size)
                obj=size/2*np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]])
                corners=cv2.projectPoints(obj,rvec,tvec,k,None)[0].reshape(4,2)
                corners+=rng.normal(0,.09 if layer=="outer" else .065,(4,2))
                _,_,visual=select(tag,corners,k,None,prior)
                visual_only.append(visual)
                fit=fit_down_square(tag,corners,k,None,prior,max_px=DOWN_TAG_MAX_REPROJECTION_PX)
                self.assertIsNotNone(fit)
                self.assertLess(np.linalg.norm(fit.position-target),.01)
                yaw_error=math.remainder(NestedTag.yaw(SimpleNamespace(pose=fit))-np.arctan2(r[1,0],r[0,0]),math.tau)
                self.assertLess(abs(yaw_error),.015)
                fitted.append(SimpleNamespace(pose=fit))
                if frame==0:
                    corners[0]+=[12.,-12.]
                    self.assertIsNone(fit_down_square(tag,corners,k,None,prior,
                                                     max_px=DOWN_TAG_MAX_REPROJECTION_PX))
            if all(q is not None for q in visual_only):
                old_disagreements+=np.linalg.norm(visual_only[0][0]-visual_only[1][0])>.045
            expected=fitted[0 if frame<3 else 1]
            self.assertIs(nested.choose(100_000+80_000*frame,*fitted),expected)
        self.assertGreater(old_disagreements,0)

    def test_roi_reports_real_image_coordinates_and_recovers_outside_roi(self):
        from unittest.mock import Mock
        frame=np.zeros((800,1280),np.uint8)
        inner=np.array([[200.,200.],[220.,200.],[220.,220.],[200.,220.]])
        detection={"id":0,"hamming":0,"lb-rb-rt-lt":inner}
        det=Mock()
        det.detect.return_value=[detection]
        h=NestedTag.detect_in_view(det,frame,0,try_full=True)
        self.assertEqual(det.detect.call_count,1)
        np.testing.assert_allclose(h["lb-rb-rt-lt"],inner+[384,144])
        det.reset_mock()
        det.detect.side_effect=[[],[detection]]
        h=NestedTag.detect_in_view(det,frame,0,try_full=True)
        self.assertEqual(det.detect.call_count,2)
        np.testing.assert_allclose(h["lb-rb-rt-lt"],inner)

    def test_plate_surfaces_cover_without_overlaps_or_gaps(self):
        counts=np.zeros((1020,1020),np.uint8)
        for _,x,y,w,h in rectangles():
            counts[y+60:y+60+h,x+60:x+60+w]+=1
        self.assertTrue(np.all(counts==1))


if __name__=="__main__":
    unittest.main()
