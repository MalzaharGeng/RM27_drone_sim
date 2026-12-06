"""Regression for preflight deque handling and wrapped NED attitude math."""
from collections import deque
import math
import unittest

try:
    import rclpy
    from gz.transport import Node
except ImportError:
    rclpy=None

if rclpy is not None:
    from sitl_f04_flight import ne, quat, robust


@unittest.skipUnless(rclpy is not None, "source the candidate ROS environment")
class SensorFlightTests(unittest.TestCase):
    def test_robust_velocity_rejects_one_stereo_outlier_in_deque(self):
        rows=deque()
        for i in range(10):
            pt=(i*.006,i*-.009) if i!=4 else (.30,-.42)
            rows.append((1_000_000+i*30_000,pt,()))
        p,v=robust(rows)
        self.assertAlmostEqual(v[0],.2,places=5)
        self.assertAlmostEqual(v[1],-.3,places=5)
        self.assertAlmostEqual(p[0],.054,places=5)
        self.assertIsNone(robust(deque()))
        self.assertIsNone(robust(deque(list(rows)[:2])))

    def test_measured_yaw_rotation_to_px4_ne(self):
        n,e=ne((1.,0.),math.pi/2)
        self.assertAlmostEqual(n,-1.)
        self.assertAlmostEqual(e,0.)
        w,x,y,z=quat(0.,0.,math.pi/2)
        self.assertAlmostEqual(w,2**-.5)
        self.assertAlmostEqual(z,2**-.5)
        self.assertEqual((x,y),(0.,0.))
