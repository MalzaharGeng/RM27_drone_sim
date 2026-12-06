"""Compare Gazebo IMU exposure, bridge delivery and PX4 uORB updates."""

import argparse
import csv
import json
from pathlib import Path

from pyulog import ULog


def summarize(stamps):
    gaps=[(b-a,a,b) for a,b in zip(stamps,stamps[1:])]
    if not gaps:
        return dict(samples=len(stamps),largest_gap_us=None)
    dt,a,b=max(gaps)
    return dict(samples=len(stamps),largest_gap_us=dt,gap_from_us=a,gap_to_us=b,
                repeated=sum(gap==0 for gap,_,_ in gaps),backward=sum(gap<0 for gap,_,_ in gaps))


def audit(d):
    def read(file):
        with (d/file).open() as f:
            return list(csv.DictReader(f))
    paths=list((d/"px4").rglob("*.ulg"))
    if len(paths)!=1:
        raise ValueError("expected one closed, full PX4 ULog")
    log=ULog(str(paths[0]))
    px={q.name:q.data for q in log.data_list if q.multi_id==0}
    source=[int(r["source_sim_us"]) for r in read("gazebo_imu.csv")]
    bridge=read("px4_imu_callback.csv")
    exposures=[int(r["source_sim_us"]) for r in bridge]
    # Only compare identical simulator instants; subscriptions can start at different times.
    lo,hi=max(source[0],exposures[0]),min(source[-1],exposures[-1])
    if lo>=hi:
        raise ValueError("missing overlapping samples")
    scope=lambda times:[ts for ts in times if lo<=ts<=hi]
    taps=set(scope(source))
    observed=set(scope(exposures))
    offsets=[int(r["px4_callback_us"])-int(r["source_sim_us"]) for r in bridge]
    trace={k:summarize(scope([int(x) for x in px[k]["timestamp"]])) if k in px else None
           for k in ("sensor_accel","sensor_gyro","vehicle_imu","vehicle_local_position")}
    injection=d/"imu_diagnostic_injected_at_us.txt"
    injected=(injection.read_text().strip() if injection.is_file() else "none")
    impact=None
    if injected.isdecimal():
        at=int(injected)
        imu=px["vehicle_imu"]
        local=px["vehicle_local_position"]
        select=lambda topic:(topic["timestamp"]>=at)&(topic["timestamp"]<=at+4_000_000)
        initial=float(local["z"][local["timestamp"]<at][-1])
        impact=dict(injection_us=at,down_estimate_excursion_m=float(
                       max(abs(local["z"][select(local)]-initial))),
                    max_vertical_speed_m_s=float(max(abs(local["vz"][select(local)]))),
                    max_delta_velocity_dt_us=int(max(imu["delta_velocity_dt"][select(imu)])),
                    max_delta_angle_dt_us=int(max(imu["delta_angle_dt"][select(imu)])))
    return dict(run=d.name,window_sim_us=[lo,hi],source=summarize(scope(source)),impact=impact,
                bridge=summarize(scope(exposures)),bridge_forwarded=summarize(scope(
                    [int(r["source_sim_us"]) for r in bridge if r.get("forwarded","1")=="1"])),
                source_only_samples=len(taps-observed),bridge_only_samples=len(observed-taps),
                callback_minus_exposure_us=[min(offsets),max(offsets)],ulog=trace,
                log_dropouts=len(log.dropouts),
                ever_armed=bool((px["vehicle_status"]["arming_state"]==2).any()),
                px4_accel_timeouts=[int(m.timestamp) for m in log.logged_messages
                                    if "Accel #0 fail:  TIMEOUT" in m.message])


def verify_regression(baseline, guarded):
    """Check equivalent gap injection and bounded post-gap navigation."""
    a,b=baseline["impact"],guarded["impact"]
    if a is None or b is None or a["injection_us"]!=b["injection_us"]:
        raise ValueError("compare the same injected interval in both runs")
    for case in (baseline,guarded):
        if (case["ever_armed"] or case["log_dropouts"] or not case["px4_accel_timeouts"]
                or case["source_only_samples"] or case["bridge_only_samples"]
                or case["bridge_forwarded"]["largest_gap_us"]!=324_000):
            raise ValueError(f"incompatible regression evidence: {case['run']}")
    if (a["max_delta_velocity_dt_us"]<300_000 or a["down_estimate_excursion_m"]<.5
            or b["max_delta_velocity_dt_us"]>20_000 or b["max_delta_angle_dt_us"]>20_000
            or b["down_estimate_excursion_m"]>.05 or b["max_vertical_speed_m_s"]>.10):
        raise ValueError("IMU gap regression requirements did not pass")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run",type=Path)
    cli.add_argument("--baseline",type=Path)
    args=cli.parse_args()
    report=audit(args.run)
    if args.baseline:
        verify_regression(audit(args.baseline),report)
        report["gap_regression"]="PASS"
    print(json.dumps(report,indent=2))
