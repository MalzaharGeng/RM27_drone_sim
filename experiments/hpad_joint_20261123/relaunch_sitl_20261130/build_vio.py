"""Build an observation-only VIO copy. Never overwrite the locked input node."""
import argparse
from pathlib import Path
import shlex
import subprocess

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
OLD = EXP / "viewer_fresh_20261126"
SOURCE = OLD / "node_src/src/stereo_inertial_sim_node.cpp"
BINARY = "stereo_inertial_sim_node"
OUT = HERE / "build" / "vio_isolation"

# Service only on the serial frame-processing thread. The marker is in the
# unique run root and created by the pilot only after its post-disarm checks.
HELPER = r'''
// Observation-only, one way for this run. Keeps native frames and the same
// bridge connection but invalidates navigation samples before the gate.
class GroundVioIsolation {
 public:
  void apply(ORB_SLAM3::System& slam, ORB_SLAM3::System::NavigationState& nav, int state,
             uint64_t clock_epoch, double sim_time) {
    if (dir_.empty()) return;
    if (!isolated_) {
      const auto now = std::chrono::steady_clock::now();
      if (now < poll_at_) return;
      poll_at_ = now + std::chrono::milliseconds(100);
      if (!std::ifstream(dir_ + "/GROUND_ISOLATE").good()) return;
      isolated_ = true;
      out_.open(dir_ + "/ground_source.csv");
      out_ << "src_sim_us,src_px,src_py,src_pz,src_vx,src_vy,src_vz,"
           << "map_id,ref_epoch,clock_epoch,valid,vel_valid,ba2,tracking_state\n";
    }
    const auto p = nav.imuToWorld.translation();
    const auto v = nav.velocityWorld;
    out_ << std::llround(sim_time * 1e6) << ',' << p.x() << ',' << p.y()
         << ',' << p.z() << ',' << v.x() << ',' << v.y() << ',' << v.z()
         << ',' << nav.mapId << ',' << nav.referenceEpoch << ',' << clock_epoch
         << ',' << nav.valid << ',' << nav.velocityValid << ',' << nav.inertialBA2
         << ',' << state << '\n';
    if (capture_atlas_) atlasCandidate(slam, nav, state, clock_epoch, sim_time);
    nav.valid = false;
  }

 private:
  void atlasCandidate(ORB_SLAM3::System& slam, const ORB_SLAM3::System::NavigationState& nav,
                      int state, uint64_t clock_epoch, double t) {
    using SaveState = ORB_SLAM3::System::AtlasSaveState;
    if (reported_) return;
    const std::string path = dir_ + "/candidate_atlas";
    auto emit = [&](const char* event, size_t keyframes, size_t points, double wall_ms) {
      std::ofstream log(dir_ + "/ground_atlas.csv", std::ios::app);
      log << event << ',' << std::llround(t*1e6) << ',' << nav.mapId
          << ',' << nav.referenceEpoch << ',' << clock_epoch << ',' << keyframes
          << ',' << points << ',' << wall_ms << '\n';
    };
    if (requested_) {
      const auto saved = slam.GetAtlasSaveStatus();
      if (saved.state == SaveState::QUEUED || saved.state == SaveState::SAVING) return;
      reported_ = true;
      const bool same = saved.mapId == map_ && nav.mapId == map_
          && nav.referenceEpoch == ref_ && clock_epoch == clk_;
      const bool ok = saved.state == SaveState::SUCCEEDED && same && saved.keyFrames > 0
          && std::ifstream(path + ".osa", std::ios::binary).good();
      const double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - request_wall_).count();
      emit(ok ? "RAW_CANDIDATE_SAVED" : "RAW_CANDIDATE_REJECTED", saved.keyFrames, saved.mapPoints, ms);
      return;
    }
    const auto current = nav.imuToWorld.translation();
    if (!(state == ORB_SLAM3::Tracking::OK && nav.valid && nav.inertialInitialized
          && nav.inertialBA2 && nav.velocityValid && nav.velocityWorld.allFinite()
          && nav.velocityWorld.norm() <= .08f && current.allFinite() && std::isfinite(t))) {
      healthy_since_ = -1.;
      return;
    }
    if (healthy_since_ < 0 || t <= last_t_ || t-last_t_ > .12
        || nav.mapId != map_ || nav.referenceEpoch != ref_ || clock_epoch != clk_
        || (current - first_position_).norm() > .05f) {
      healthy_since_ = t;
      first_position_ = current;
      map_ = nav.mapId;
      ref_ = nav.referenceEpoch;
      clk_ = clock_epoch;
    }
    last_t_ = t;
    if (t-healthy_since_ < .50) return;
    if (std::ifstream(path + ".osa", std::ios::binary).good() || !slam.RequestAtlasSave(path)) {
      reported_ = true;
      emit("RAW_CANDIDATE_REQUEST_REFUSED", 0, 0, 0);
      return;
    }
    requested_ = true;
    request_wall_ = std::chrono::steady_clock::now();
    emit("RAW_CANDIDATE_QUEUED", 0, 0, 0);
  }

  const bool capture_atlas_ = std::getenv("RM27_ATLAS_CANDIDATE") != nullptr;
  bool requested_ = false, reported_ = false;
  double healthy_since_ = -1., last_t_ = -1.;
  unsigned long map_ = 0;
  uint64_t ref_ = 0, clk_ = 0;
  Eigen::Vector3f first_position_ = Eigen::Vector3f::Zero();
  std::chrono::steady_clock::time_point request_wall_{};
  const std::string dir_ = std::getenv("RM27_ISOLATION_DIR") ?
      std::getenv("RM27_ISOLATION_DIR") : "";
  bool isolated_ = false;
  std::chrono::steady_clock::time_point poll_at_{};
  std::ofstream out_;
};
'''


def replace(text, before, after):
    if text.count(before) != 1:
        raise ValueError("locked VIO source pattern changed")
    return text.replace(before, after)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--atlas", action="store_true", help="use a separate build directory for Atlas capture")
    args = parser.parse_args()
    out_dir = OUT.with_name("vio_isolation_atlas") if args.atlas else OUT
    out_dir.mkdir(parents=True, exist_ok=False)
    text = replace(SOURCE.read_text(), "cv::Mat imageToMat(", HELPER + "\ncv::Mat imageToMat(")
    text = replace(text, "  std::ofstream native_rx_trace_;", "  GroundVioIsolation isolation_;\n  std::ofstream native_rx_trace_;")
    for spaces in (6, 4):
        prefix = "\n" + spaces*" "
        anchor = prefix + "bridge_->Submit(nav, static_cast<uint64_t>(epoch_us), epoch,"
        text = replace(text, anchor, prefix + "isolation_.apply(*slam_, nav, state, epoch, tl);" + anchor)
    src = out_dir / SOURCE.name
    src.write_text(text)
    build = OLD / "node_build"
    commands = subprocess.check_output(["ninja", "-C", str(build), "-t", "commands", BINARY], text=True).splitlines()
    compile_args = shlex.split(next(c for c in commands if f" -c {SOURCE}" in c))
    compile_args.insert(1, "-I"+str(SOURCE.parent))
    original_object = compile_args[compile_args.index("-o")+1]
    obj = str(out_dir / "isolation.o")
    for flag, value in (("-MT",obj), ("-MF",obj+".d"), ("-o",obj), ("-c",str(src))):
        if flag in compile_args:
            compile_args[compile_args.index(flag)+1] = value
    subprocess.run(compile_args, cwd=build, check=True)
    link_line = next(c for c in commands if f" -o {BINARY} " in c).split(" && ")
    link = shlex.split(next(c for c in link_line if f" -o {BINARY} " in c))
    link[link.index(original_object)] = obj
    link[link.index("-o")+1] = str(out_dir / BINARY)
    subprocess.run(link, cwd=build, check=True)
    with (out_dir/"inputs.sha256").open("w") as out:
        subprocess.run(["sha256sum", str(SOURCE), str(src), str(out_dir/BINARY)], stdout=out, check=True)


if __name__ == "__main__":
    main()
