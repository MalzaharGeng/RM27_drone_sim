"""Validate, seal and export a single SITL profile."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shlex
import subprocess

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ROOT = EXP.parents[1]
SUPERVISOR_RADIUS_M = 11.7
AUDIT_RADIUS_M = .55
AUDIT_HEIGHT_TOLERANCE_M = .30
AUDIT_MAX_SPEED_M_S = .20

ENV = {
    "preflight_s": "SIM_PREFLIGHT_SECONDS",
    "await_vio_s": "SIM_AWAIT_VIO_SECONDS",
    "takeoff_alt_m": "TAKEOFF_ALT",
    "excite_s": "EXCITE_SECONDS",
    "slow_period_s": "EXCITE_SLOW_PERIOD",
    "slow_angle_deg": "EXCITE_SLOW_DEG",
    "fast_period_s": "EXCITE_FAST_PERIOD",
    "fast_angle_deg": "EXCITE_FAST_DEG",
    "init_settle_s": "INIT_SETTLE",
    "position_hold_s": "POSITION_HOLD",
    "duration_s": "DURATION",
}


def keys(value, names, label):
    if not isinstance(value, dict) or value.keys() != set(names.split()):
        raise ValueError(f"{label}: expected exactly {names}")


def bounded(value, lo, hi, label, integer=False):
    if type(value) not in ((int,) if integer else (int, float)) or not lo <= value <= hi:
        raise ValueError(f"{label}: expected a number in [{lo}, {hi}]")
    return value


def route_distance(route):
    initial = route["initial_forward_m"]
    return initial + math.hypot(route["forward_m"] - initial, route["right_m"])


def profile(path):
    cfg = json.loads(path.read_text(encoding="utf-8"))
    keys(cfg, "route startup display", "profile")
    route, start, display = (cfg[k] for k in ("route", "startup", "display"))
    keys({k: v for k, v in route.items() if k not in {"use_surveyed_pad_xy", "arrival_est_speed_m_s"}} if isinstance(route, dict) else route,
         "initial_forward_m descend_at_forward_m forward_m right_m down_m hover_enu_m landing_height_enu_m dwell_sim_s completion_hold_s speed_m_s", "route")
    if type(route.get("use_surveyed_pad_xy", False)) is not bool:
        raise ValueError("route.use_surveyed_pad_xy: expected true or false")
    bounded(route.get("arrival_est_speed_m_s", .20), .12, .20, "arrival_est_speed_m_s")
    for key, lo, hi in (
        ("initial_forward_m", 4.5, 5.5), ("descend_at_forward_m", 5.6, 7.0),
        ("forward_m", 10.0, 11.0), ("right_m", -1.5, -.5), ("down_m", 2.3, 2.9),
        ("dwell_sim_s", 2.0, 15.0), ("completion_hold_s", .5, 15.0), ("speed_m_s", .15, .40),
    ):
        bounded(route[key], lo, hi, key)
    if route_distance(route) >= SUPERVISOR_RADIUS_M:
        raise ValueError("route exceeds the fixed supervision radius")
    for key, limits in (
        ("hover_enu_m", ((23.15, 24.25), (7.51, 8.61), (1.45, 2.05))),
        ("landing_height_enu_m", ((.24, .33), (.34, .41))),
    ):
        point = route[key]
        if not isinstance(point, list) or len(point) != len(limits):
            raise ValueError(f"{key}: expected {len(limits)} values")
        for value, (lo, hi) in zip(point, limits):
            bounded(value, lo, hi, key)
    # Older snapshots used Tag braking unconditionally. Keep their replay semantics.
    if isinstance(start, dict) and start.keys() == ENV.keys():
        start["tag_brake"] = True
    optional = {"pad_hold_while_waiting_vio"}
    if not isinstance(start, dict):
        raise ValueError("startup: expected an object")
    keys({k: v for k, v in start.items() if k not in optional},
         " ".join((*ENV, "tag_brake")), "startup")
    if type(start.get("pad_hold_while_waiting_vio", False)) is not bool:
        raise ValueError("startup.pad_hold_while_waiting_vio: expected true or false")
    if type(start["tag_brake"]) is not bool:
        raise ValueError("startup.tag_brake: expected true or false")
    for key, lo, hi in (
        ("preflight_s", 12, 60), ("await_vio_s", 20, 75), ("takeoff_alt_m", .60, .85),
        ("excite_s", 10, 20), ("slow_period_s", 2.0, 3.5), ("slow_angle_deg", 2., 4.),
        ("fast_period_s", .40, .75), ("fast_angle_deg", 4., 8.),
        ("init_settle_s", 2., 8.), ("position_hold_s", 2., 8.), ("duration_s", 180, 450),
    ):
        bounded(start[key], lo, hi, key, integer=key == "duration_s")
    keys(display, "observe fps", "display")
    if type(display["observe"]) is not bool:
        raise ValueError("display.observe: expected true or false")
    bounded(display["fps"], 15, 30, "display.fps", integer=True)
    return cfg


def environment(cfg):
    route = cfg["route"]
    vals = {env: cfg["startup"][key] for key, env in ENV.items()}
    vals.update(PAD_TAG_BRAKE=int(cfg["startup"]["tag_brake"]),
                OUTBOUND_PAD_WAIT_HOLD=int(cfg["startup"].get("pad_hold_while_waiting_vio", False)),
                OUTBOUND_USE_PAD_ANCHOR=int(route.get("use_surveyed_pad_xy", False)),
                DISTANCE=f"{route_distance(route):.6f}", SIM_NAV_SPEED=route["speed_m_s"],
                SIM_COMPLETION_HOLD_SECONDS=route["completion_hold_s"],
                SUP_MAX_XY=SUPERVISOR_RADIUS_M, DUAL_GUI_HZ=cfg["display"]["fps"],
                HEADLESS_GZ=int(not cfg["display"]["observe"]))
    return vals


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("check", "prepare", "env"))
    ap.add_argument("profile", type=Path)
    ap.add_argument("--run")
    args = ap.parse_args()
    try:
        cfg = profile(args.profile)
        if args.command in ("check", "prepare"):
            lock = HERE / "baseline.sha256"
            subprocess.run(["sha256sum", "--strict", "--quiet", "-c", str(lock)],
                           cwd=ROOT, check=True)
        if args.command == "prepare":
            if not args.run or not re.fullmatch(r"auto_kf_dual_outbound_[a-z0-9_]{1,55}", args.run):
                raise ValueError("use a fresh auto_kf_dual_outbound_* run ID")
            run = HERE / "runs" / args.run
            run.parent.mkdir(exist_ok=True)
            run.mkdir()
            (run / "outbound_profile.json").write_text(json.dumps(cfg, indent=2) + "\n")
            (run / "outbound_baseline.sha256").write_bytes(lock.read_bytes())
            build = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
            package = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in (HERE / name for name in ("launch.sh", "config.py", "navigation.py", "pilot.py", "audit.py", "pad_wait.py", "pad_route.py"))}
            (run / "outbound_build.json").write_text(json.dumps({"git_head": build, "source_sha256": package}, indent=2) + "\n")
        elif args.command == "env":
            for k, v in environment(cfg).items():
                print(f"export {k}={shlex.quote(str(v))}")
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        ap.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
