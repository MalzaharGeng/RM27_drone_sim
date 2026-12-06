import json
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bootstrap_reference import yaw_matrix
from f04_board_anchor import body_pose
from f04_board_feedback import BoardFeedback
from f04_fusion_edge import FusionEdge


class FusionReferenceTest(unittest.TestCase):
    def test_callbacks_on_different_sides_of_first_fusion(self):
        t=32_748_000
        before=(t-1000,t-4000,(0.,0.,0.),0.,(3,1,1,3,1),False)
        edge=FusionEdge()
        self.assertEqual(edge.step(t,True,before),(False,None))
        same_valid_cache=(*before[:-1],True)
        self.assertEqual(edge.step(t,True,same_valid_cache),(False,None))
        after=(t,t-4000,(.071,-.441,0.),0.,(4,2,1,4,2),True)
        self.assertEqual(edge.step(t,True,after),(True,None))
        self.assertEqual(edge.step(t+20_000,False,after)[1],"px4_visual_fusion_interrupted")

    def test_pre_lock_extra_jump_and_post_lock_reference_change_rejected(self):
        edge=FusionEdge()
        t=10_000_000
        epoch=(1,1,1,1,1)
        self.assertEqual(edge.step(t,True,(t,t,(0,0,0),0,epoch,True)),(True,None))
        jump=(t+1000,t+1000,(.45,0,0),0,(2,1,1,2,1),True)
        self.assertEqual(edge.step(t,True,jump)[1],"px4_position_or_heading_jump")
        self.assertEqual(edge.step(t,True,jump,epoch)[1],"px4_reference_reset_after_registration")


class BoardReferenceTest(unittest.TestCase):
    def test_paired_rendered_observations_survive_recorded_size_of_navigation_bias(self):
        root=Path(__file__).resolve().parent/"evidence/direct_f04_anchor_fixture_multi_20261203"
        log=json.loads((root/"result.json").read_text())
        for key in ("gate","hover_a","hover_b","retreat"):
            p=log[key]["pose_enu_xyz_rpy"]
            r,q,y=p[3:]
            cx,sx,cy,sy=np.cos(r),np.sin(r),np.cos(q),np.sin(q)
            body=yaw_matrix(y)@np.array([[cy,sy*sx,sy*cx],[0,cx,-sx],[-sy,cy*sx,cy*cx]])
            frames=[cv2.imread(str(root/f"{key}_{eye}.png"),0) for eye in ("left","right")]
            for shift in ((.075,.03,-.11),(-.06,-.025,.075)):
                fix=body_pose(frames,np.array(p[:3])+shift,body)
                self.assertIsNotNone(fix,key)
                self.assertLess(np.linalg.norm(np.array(fix["enu"])-p[:3]),.008)
            self.assertIsNone(body_pose([frames[0],np.zeros_like(frames[1])],p[:3],body),key)

    def test_local_pattern_reacquisition_when_full_grid_detector_misses(self):
        here=Path(__file__).resolve().parent/"evidence"
        root=here/"direct_f04_anchor_fixture_dropout_20261203"
        run=here/"direct_f04_stable_20261203_01"
        p=json.loads((root/"result.json").read_text())["fixed_ground"]["pose_enu_xyz_rpy"][:3]
        q=next(r for r in map(json.loads,(run/"board_camera_observations.jsonl").read_text().splitlines())
               if r["exposure_us"]==89_596_000)
        self.assertIsNone(q["result"])
        att=min((r for r in map(json.loads,(run/"feedback.jsonl").read_text().splitlines())
                 if r["event"]=="attitude" and r["sim_s"]),key=lambda r:abs(r["sim_s"]-q["prior_us"]/1e6))
        ref=next(r for r in map(json.loads,(run/"timeline.jsonl").read_text().splitlines())
                 if r["event"]=="flight_reference")
        from f04_board_anchor import body_rotation
        r=body_rotation(att["q"],ref["yaw_transform"])
        frames=[cv2.imread(str(root/f"fixed_ground_{eye}.png"),0) for eye in ("left","right")]
        hint=np.asarray(q["prior_enu"])+[-.021,-.026,-.012]
        with patch("f04_board_anchor.cv2.findChessboardCornersSB",return_value=(False,None)):
            fix=body_pose(frames,q["prior_enu"],r,hint)
            self.assertIsNotNone(fix)
            self.assertLess(np.linalg.norm(np.array(fix["enu"])-p),.008)
            self.assertIsNone(body_pose([frames[0],255-frames[1]],q["prior_enu"],r,hint))

    def test_requires_fresh_same_reference_coherent_samples_and_smoothes_correction(self):
        f=BoardFeedback()
        for i in range(5):
            r=dict(exposure_us=1_000_000+i*35_000,mono=2.,
                   epoch=[1],prior_enu=(25,8,1.6),result={"enu":(24.93,8.,1.70)})
            self.assertFalse(f.ingest(r,1.14,2.1,[0]))
            self.assertTrue(f.ingest(r,1.14,2.1,[1]))
        self.assertFalse(f.ingest(r,1.14,2.1,[1]))
        self.assertIsNone(f.correction(1.35))
        c=f.correction(1.15)
        self.assertFalse(f.track(c,.05))
        for _ in range(30):
            f.track(c,.05)
        self.assertTrue(f.track(c,.05))
        self.assertAlmostEqual(f.offset[2],.10)
