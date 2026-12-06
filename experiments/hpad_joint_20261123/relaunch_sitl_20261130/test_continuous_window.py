import unittest
from stage2.continuous_window import GroundWindow

class GroundWindowTests(unittest.TestCase):
    def test_duplicate_and_empty_polls_cannot_supply_a_window(self):
        w=GroundWindow()
        for i in range(60):
            self.assertFalse(w.update(90_000,valid=True,contrary=False,boundary=0))
            self.assertFalse(w.update(None,valid=False,contrary=False,boundary=0))
        self.assertEqual(len(w.samples),1)

    def test_contiguous_new_frames_qualify_across_one_asynchronous_poll(self):
        w=GroundWindow()
        for i in range(1,41):
            self.assertFalse(w.update(None,valid=False,contrary=False,boundary=0))
            ok=w.update(i*40_000,valid=True,contrary=False,boundary=0)
        self.assertTrue(ok)
        self.assertFalse(w.update(2_000_000,valid=True,contrary=False,boundary=0))
        self.assertEqual(len(w.samples),1)

    def test_explicit_sensor_disagreement_breaks_window(self):
        w=GroundWindow()
        for i in range(1,30):
            self.assertFalse(w.update(i*40_000,valid=True,contrary=False,boundary=0))
        self.assertFalse(w.update(None,valid=False,contrary=True,boundary=0))
        self.assertFalse(w.samples)
