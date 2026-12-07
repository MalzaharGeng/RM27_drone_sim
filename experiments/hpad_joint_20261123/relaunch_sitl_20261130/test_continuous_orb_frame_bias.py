"""Protect use of the same IMU interval for the bias and motion edges."""
import unittest

from stage2.continuous_build_orb_frame_bias import instrument_branch


class OptimizerBiasIntervalTests(unittest.TestCase):
    def branch(self, *, frame):
        member = "mpImuPreintegratedFrame" if frame else "mpImuPreintegrated"
        bad = "nBad=0" if frame else "nBad = 0"
        return f"""    EdgeInertial* ei = new EdgeInertial(pFrame->{member});
    Eigen::Matrix3d InfoG = pFrame->mpImuPreintegrated->C.block<3,3>(9,9).cast<double>().inverse();
    Eigen::Matrix3d InfoA = pFrame->mpImuPreintegrated->C.block<3,3>(12,12).cast<double>().inverse();
    int {bad};
    // Recover optimized pose, velocity and biases
"""

    def test_only_previous_frame_legacy_mode_can_use_keyframe_covariance(self):
        for frame in (True,False):
            for legacy in (True,False):
                with self.subTest(frame=frame,legacy=legacy):
                    graph=instrument_branch(self.branch(frame=frame),previous_frame=frame,
                                            use_legacy_interval=legacy)
                    self.assertIn("new EdgeInertial(&rm27_motion_interval)",graph)
                    self.assertIn("bias_walk_information<9>(rm27_bias_interval)",graph)
                    self.assertIn("bias_walk_information<12>(rm27_bias_interval)",graph)
                    if frame and legacy:
                        self.assertIn("rm27_bias_interval=*pFrame->mpImuPreintegrated;",graph)
                    else:
                        self.assertIn("rm27_bias_interval=rm27_motion_interval;",graph)

    def test_changed_graph_layout_fails_closed(self):
        original=self.branch(frame=True)
        with self.assertRaises(ValueError):
            instrument_branch(original.replace("(12,12)","(11,11)"),previous_frame=True)


if __name__=="__main__":
    unittest.main()
