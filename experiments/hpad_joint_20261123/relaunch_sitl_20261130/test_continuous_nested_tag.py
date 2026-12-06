from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent/"stage2"))
from continuous_nested_tag import NestedTag
from continuous_nested_world import rectangles


class NestedTagTests(unittest.TestCase):
    def test_handoff_requires_four_agreeing_exposures_and_rejects_reversal(self):
        nested=NestedTag(lambda *a,**k:None,None)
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
