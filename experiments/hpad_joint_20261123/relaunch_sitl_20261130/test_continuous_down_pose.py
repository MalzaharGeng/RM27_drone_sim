import math
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from stage2.acceptance import DOWN_TAG_MAX_REPROJECTION_PX
from stage2.continuous_down_pose import reprojection_px, select_down_pose


class DownPoseTests(unittest.TestCase):
    def setUp(self):
        axes = np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
        arm = np.array([.026,0.,-.0336])
        optical = np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])
        center = np.array([13.142631,7.032968,1.9203])
        self.tag = axes,center,optical,arm,.136
        self.k = np.array([[640.,0.,640.],[0.,640.,400.],[0.,0.,1.]])
        self.pos = np.array([13.08,7.02,2.605])
        self.att = np.diag([-1.,-1.,1.])
        points = center + .068*np.array([[-1.,1.,0.],[1.,1.,0.],[1.,-1.,0.],[-1.,-1.,0.]]) @ axes.T
        rays = (points-self.pos-self.att@arm) @ (self.att@optical)
        plane = rays@self.k.T
        self.corners = plane[:,:2]/plane[:,2:]
        # Fit translation with attitude held at a nearly one-degree yaw bias.
        a = math.radians(.94)
        c,s = math.cos(a),math.sin(a)
        yaw = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])@self.att
        rcw = (yaw@optical).T
        uv = cv2.undistortPoints(self.corners.reshape(4,1,2),self.k,None).reshape(4,2)
        q = (points-center)@rcw.T
        matrix = np.tile(np.eye(3)[:2],(4,1))
        matrix[:,2] = -uv.ravel()
        translation,*_ = np.linalg.lstsq(matrix,(uv*q[:,2:3]-q[:,:2]).ravel(),rcond=None)
        self.previous = center-rcw.T@translation-yaw@arm

        self.visual = (self.pos,self.att)
        self.biased = (self.previous,yaw)

    def choose(self, visual, fallback=None):
        return select_down_pose(self.tag,self.corners,self.k,None,visual,
                                fallback=fallback,max_px=DOWN_TAG_MAX_REPROJECTION_PX)

    def test_does_not_replace_a_good_visual_pose_with_the_biased_prior(self):
        fallback = Mock(return_value=self.biased)
        pose = self.choose(self.visual,fallback)
        fallback.assert_not_called()
        self.assertEqual(pose.source,"image")
        self.assertLess(pose.reprojection_px,.001)
        np.testing.assert_allclose(pose.position,self.pos)

    def test_fallback_has_the_same_pixel_limit(self):
        bias = reprojection_px(self.tag,self.corners,self.k,None,self.biased)
        self.assertGreater(bias,DOWN_TAG_MAX_REPROJECTION_PX)
        self.assertLess(bias,1.7)
        self.assertIsNone(self.choose(None,lambda:self.biased))
        self.assertIsNone(self.choose(None))
        pose = self.choose(None,lambda:self.visual)
        self.assertEqual(pose.source,"attitude_fallback")
        self.assertLess(pose.reprojection_px,.001)
