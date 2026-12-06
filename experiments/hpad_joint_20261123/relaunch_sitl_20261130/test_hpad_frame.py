import math
import unittest

from hpad_frame import HpadFrame


class HpadFrameTests(unittest.TestCase):
    def test_enu_to_px4_preserves_north_east_and_down(self):
        f=HpadFrame((13.,7.,2.),(.3,.5,-.1),0.,("map",1))
        x=f.to_ned((14.,9.,3.),epoch=f.epoch)
        for got,expected in zip(x,(2.3,1.5,-1.1)):
            self.assertAlmostEqual(got,expected)
        self.assertEqual(f.to_enu(x,epoch=f.epoch),(14.,9.,3.))

    def test_nonzero_yaw_and_epoch(self):
        f=HpadFrame((13.,7.,2.),(.3,.5,-.1),math.pi/2,("map",2))
        result=f.to_ned((14.,7.,2.),epoch=f.epoch)
        self.assertAlmostEqual(result[0],-.7)
        self.assertAlmostEqual(result[1],.5)
        self.assertAlmostEqual(abs(f.yaw_to_ned(0.,epoch=f.epoch)),math.pi)
        with self.assertRaises(ValueError):
            f.to_ned((14.,7.,2.),epoch=("map",3))

    def test_registration_does_not_take_height_from_tracking(self):
        f=HpadFrame.from_observation(survey_origin=(13,7,2),local_ground_down=-.08,
                                      stereo_enu=(13.1,7.2,2.9),vision_ned=(.5,.2,-.9),
                                      yaw_delta=0.,epoch=(1,))
        self.assertAlmostEqual(f.ned_origin[0],.3)
        self.assertAlmostEqual(f.ned_origin[1],.1)
        self.assertEqual(f.ned_origin[2],-.08)
