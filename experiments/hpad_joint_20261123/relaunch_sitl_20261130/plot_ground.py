"""Plot diagnostics with each stream anchored at its first ground sample."""
import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"outbound_sitl"))
from ground_audit import csv_stream, read_ulog, source_in_ned, transitions


COL = ("src_px", "src_py", "src_pz", "src_vx", "src_vy", "src_vz", "map_id", "ref_epoch", "clock_epoch")


def show(ax, d, name, seconds):
    logs, _, _ = read_ulog(d)
    t0 = transitions(logs["vehicle_status"], "arming_state", 2, 1)[0]
    base = csv_stream(d/"gate_snapshot.csv", "src_sim_us",
                      COL+("have_reference", "flight_qw", "flight_qx", "flight_qy", "flight_qz"))
    raw_path = d/"ground_source.csv"
    if raw_path.is_file():
        raw = csv_stream(raw_path, "src_sim_us", COL)
        idx = base["timestamp"] < raw["timestamp"][0]
        raw = {k: np.r_[base[k][idx], v] for k, v in raw.items()}
    else:
        raw = base
    src = source_in_ned(raw, base, t0)
    truth = csv_stream(d/"truth.csv", "sim_us", ("z",))
    for stream, field, sign, label, color in (
        (truth, "z", 1, "Gazebo truth", "#151b25"),
        (src, "src_pz", -1, "VIO source (rotated to NED)", "#b2472b"),
        (logs["vehicle_visual_odometry"], "position[2]", -1, "PX4 vision input", "#267c80"),
        (logs["vehicle_local_position"], "z", -1, "PX4 EKF output", "#3d56a0"),
    ):
        t = (stream["timestamp"].astype("int64")-t0)/1e6
        take = (t >= -.04) & (t < seconds)
        t, z = t[take], stream[field][take].astype(float)
        z = sign*(z-z[0])
        z[np.r_[False, np.diff(t)>.16]] = np.nan
        ax.plot(t, z, lw=1.65, color=color, label=label)
    if raw_path.is_file():
        first = (int(csv_stream(raw_path, "src_sim_us", ("src_pz",))["timestamp"][0])-t0)/1e6
        ax.axvline(first, lw=1., ls="--", color="#535c68", label="Isolation starts")
    ax.set(title=name, xlabel="Simulator time since disarm (s)", ylabel="Estimated rise (m)")
    ax.set_xlim(0, seconds)
    ax.grid(alpha=.22)
    ax.legend(loc="best", frameon=False, fontsize=8)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("observed", type=Path)
    p.add_argument("isolated", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.1), layout="constrained")
    show(axes[0], args.observed, "Ground output kept active · 22° touchdown", 60)
    show(axes[1], args.isolated, "Ground output isolated · near upright", 28)
    fig.savefig(args.output, dpi=165)


if __name__ == "__main__":
    main()
