#!/usr/bin/env python3
"""Passive terminal status for the local a09 SITL debug profile."""
import argparse
import json
import math
from pathlib import Path
import re
import time

TAIL_LIMIT = 256 * 1024
EVENT = re.compile(rb'^\s*\{"event"\s*:\s*"([^"]+)"')
STALE_S = 2.0

class LogTail:
    def __init__(self, path, events):
        self.path = path
        self.events = {name.encode(): name for name in events}
        self.latest = {}
        self.offset = None

    def poll(self):
        try:
            with self.path.open("rb") as f:
                end = f.seek(0, 2)
                if end == self.offset:
                    return
                if self.offset is not None and end < self.offset:
                    self.latest.clear()
                    self.offset = None
                start = max(self.offset or 0, end - TAIL_LIMIT)
                f.seek(start)
                if start != (self.offset or 0):
                    # The bounded catch-up window may start in the middle of a line.
                    f.readline(end - start)
                begin = f.tell()
                data = f.read(end - begin)
        except FileNotFoundError:
            return
        end_line = data.rfind(b"\n") + 1
        self.offset = begin + end_line  # a partial row is picked up on the next poll
        found = set()
        for line in reversed(data[:end_line].split(b"\n")):
            match = EVENT.match(line)
            if match is None:
                continue
            event = self.events.get(match[1])
            if event is None or event in found:
                continue
            try:
                self.latest[event] = json.loads(line)
            except (ValueError, UnicodeError):
                continue
            found.add(event)
            if len(found) == len(self.events):
                break

def vector(values):
    if len(values) != 3 or not all(isinstance(x, (float, int)) and math.isfinite(x) for x in values):
        return "--"
    return "(" + ", ".join(f"{v:+.2f}" for v in values) + ")"

def indicator(value):
    return "是" if value is True else "否" if value is False else "--"

def snapshot(timeline, feedback, now):
    def valid_row(row):
        return row and 0 <= now - row.get("mono_s", -1) <= STALE_S

    phase_rows = [r for r in timeline.values() if r.get("sim_s") is not None]
    last = max(phase_rows, key=lambda r: r["mono_s"]) if phase_rows else None
    header = f"仿真 {last['sim_s']:.1f}s | 阶段 {last['phase']}" if last else "等待阶段日志"
    if last and not valid_row(last):
        header += "（未刷新）"

    pos = feedback.get("local_position", {})
    ev = feedback.get("vision", {})
    health = feedback.get("vio", {})
    flags = feedback.get("estimator_status_flags", {})
    mode = timeline.get("control", {})
    state = timeline.get("status", {})
    cols = [header]
    for name, row in (("PX4 EKF", pos), ("VIO EV", ev)):
        if valid_row(row):
            suffix = "" if name == "VIO EV" or all(row.get("valid", [])[:2]) else "（位置无效）"
            cols.append(f"{name} {vector(row.get('ned', []))}m{suffix}")
        else:
            cols.append(f"{name} {'过期' if row else '--'}")

    velocity = pos.get("velocity", [])
    if valid_row(pos) and all(pos.get("valid", [0]*5)[2:4]) and vector(velocity) != "--":
        cols.append(f"速度 {math.hypot(*velocity):.2f} m/s")
    if valid_row(health):
        h = health.get("health", {})
        cols.append(f"VIBA2 {indicator(h.get('inertial_ba2'))}")
    else:
        cols.append("VIBA2 --")

    fusion = flags.get("fusion", [])
    if valid_row(flags) and len(fusion) == 3:
        cols.append("EV融合(位/速/高) " + "/".join(indicator(v) for v in fusion))
    else:
        cols.append("EV融合 --")
    if valid_row(mode):
        cols.append("Offboard " + indicator(mode.get("offboard")))
    if valid_row(state):
        armed = state.get("armed")
        cols.append("已解锁 " + indicator(armed == 2 if armed in (1, 2) else None))
    if valid_row(state) and state.get("failsafe"):
        cols.append("PX4 保护")
    failure = timeline.get("stage", {}).get("first_failure")
    if failure:
        cols.append("退出原因 " + str(failure.get("reason", "--")))
    return " | ".join(cols)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("runtime", type=Path, help="isolated a09 runtime directory")
    p.add_argument("run_id", help="same lowercase ID as run_debug.sh")
    p.add_argument("--dry", action="store_true", help="monitor the disarmed audit")
    p.add_argument("--interval", type=float, default=1.0, help="refresh seconds, minimum 0.5")
    p.add_argument("--once", action="store_true", help="read one snapshot and exit")
    args = p.parse_args()
    if not re.fullmatch(r"[a-z0-9_]+", args.run_id):
        p.error("run_id must match [a-z0-9_]+")
    if not math.isfinite(args.interval) or args.interval < 0.5:
        p.error("--interval must be at least 0.5 seconds")
    runtime = args.runtime.resolve()
    run = runtime / "evidence" / f"direct_f04_continuous_{'dry' if args.dry else 'live'}_{args.run_id}"
    timeline = LogTail(run / "timeline.jsonl", ("stage", "status", "control", "finish"))
    feedback = LogTail(run / "feedback.jsonl", ("local_position", "vision", "vio", "estimator_status_flags"))
    audit = run / ("flight_audit.json" if args.dry else "continuous_audit.json")
    exit_file = run / "launcher_exit_status.txt"
    exit_seen = None
    print(f"监视 {run.name} | 坐标为本地 NED（北、东、向下）", flush=True)
    if not (run / "timeline.jsonl").exists():
        print("等待仿真写入日志…", flush=True)
    while True:
        now = time.monotonic()
        timeline.poll()
        feedback.poll()
        finished = exit_file.is_file()
        if timeline.latest or feedback.latest:
            finish = timeline.latest.get("finish")
            sample_now = finish["mono_s"] if finished and finish else now
            print(snapshot(timeline.latest, feedback.latest, sample_now), flush=True)
        if finished:
            if exit_seen is None:
                exit_seen = now
            try:
                result = json.loads(audit.read_text())
            except (FileNotFoundError, ValueError):
                if now - exit_seen >= 3 or args.once:
                    print("仿真已退出；没有完整审计结果。", flush=True)
                    return
            else:
                failure = result.get("first_failure") or {}
                why = failure.get("reason", "") if isinstance(failure, dict) else str(failure)
                print(f"审计：{result['verdict']} {why}".rstrip(), flush=True)
                return
        if args.once:
            return
        time.sleep(args.interval)

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
