"""Export stored f04 verdicts and raw records without changing the input runs."""

import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

RAW_RUNS = {
    "direct_f04_continuous_live_20261205_nested_tag_01",
    "direct_f04_continuous_dry_20261207_ready01",
    "direct_f04_continuous_dry_20261207_tof_aid01",
    "direct_f04_continuous_dry_20261207_tof_aid02",
    "direct_f04_continuous_live_20261206_full_nested_tag_04",
    "direct_f04_continuous_live_20261203_27",
}
RAW_NAMES = {
    "continuous_source.tar", "timeline.jsonl", "feedback.jsonl", "truth.csv",
    "setpoints.jsonl", "down_tag_quality.jsonl", "nested_observations.jsonl",
    "return_front_tag.jsonl", "tof_observations.csv", "turn_down_hold.jsonl",
    "raw_pressure.csv", "vio_continuity.jsonl", "controller.log", "px4.log",
    "gazebo.log", "vio.log", "continuous_profile.txt", "tof_height_aid.txt",
    "f04_opened.txt",
}
VERDICTS = (
    "continuous_audit.json", "dual_tag_audit.json", "flight_audit.json",
    "stage1_audit.json", "bench_audit.json", "independent_audit.json", "nested_audit.json",
    "continuous_result.json", "control_result.json", "result.json", "summary.json",
)


def sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def pack(run, files, destination):
    with destination.open("xb") as binary:
        with gzip.GzipFile(filename="", mode="wb", fileobj=binary, mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode="w") as bundle:
                for file in files:
                    key=Path(run.name)/file.relative_to(run)
                    info=tarfile.TarInfo(key.as_posix())
                    info.size=file.stat().st_size
                    info.mode=0o644
                    with file.open("rb") as stream:
                        bundle.addfile(info, stream)


def export(source, output):
    output.mkdir(parents=True, exist_ok=False)
    rows=[]
    filelists={}
    for run in sorted(source.iterdir()):
        if not run.is_dir() or run.is_symlink():
            continue
        top=sorted(p for p in run.iterdir() if p.is_file() and not p.is_symlink())
        files=sorted(p for p in run.rglob("*") if p.is_file() and not p.is_symlink())
        raw_selected={}
        for file in files:
            key=file.relative_to(run).as_posix()
            keep=file.suffix==".ulg" or (file.parent==run and file.name in RAW_NAMES)
            if keep:
                raw_selected[key]={"bytes":file.stat().st_size, "sha256":sha256(file)}
        filelists[run.name]=raw_selected
        recorded=[]
        first={}
        for name in VERDICTS:
            file=run/name
            if file not in top:
                continue
            data=json.loads(file.read_text())
            if not isinstance(data,dict):
                data={}
            if not first and ("verdict" in data or "passed" in data):
                first=(name,data)
            recorded.append(file)
        recorded.extend(p for p in top if p.suffix==".sha256" or (
            p.suffix==".json" and (p.name.startswith("audit") or "_audit" in p.stem)) or p.name in {
            "launch_command.txt", "git_head.txt", "continuous_profile.txt", "tof_height_aid.txt",
            "first_failure_diagnosis.json", "pressure_fixture.json", "clearance.json", "px4_parameters.json",
        })
        report=output/"runs"/run.name
        raw=""
        if run.name in RAW_RUNS:
            raw=(Path("runs")/run.name/"record.tar.gz").as_posix()
            report.mkdir(parents=True,exist_ok=True)
            pack(run,sorted(set(recorded).union(run / f for f in raw_selected)),output/raw)
        for file in sorted(set(recorded)):
            if file.stat().st_size<=4*1024*1024:
                report.mkdir(parents=True,exist_ok=True)
                shutil.copy2(file,report/file.name)
        name,data=first or ("",{})
        controller=data.get("controller")
        controller=controller if isinstance(controller,dict) else {}
        failure=data.get("first_failure") or controller.get("first_failure")
        if isinstance(failure,dict):
            failure=failure.get("reason")
        rows.append(dict(run=run.name,source=name,
                         verdict=data.get("verdict",str(data["passed"]).upper() if "passed" in data else ""),
                         phase=data.get("phase") or controller.get("phase",""),failure=failure or "",
                         pad_error_m=data.get("pad_error_m"),raw_archive=raw,
                         original_files=len(files),original_bytes=sum(p.stat().st_size for p in files)))
    with (output/"index.csv").open("x",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    with (output/"raw_inventory.json").open("x") as stream:
        json.dump(filelists,stream,indent=2)
        stream.write("\n")
    entries=sorted(p for p in output.rglob("*") if p.is_file())
    (output/"SHA256SUMS").write_text("".join(
        f"{sha256(p)}  {p.relative_to(output).as_posix()}\n" for p in entries))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    export(args.source.resolve(),args.output.resolve())
