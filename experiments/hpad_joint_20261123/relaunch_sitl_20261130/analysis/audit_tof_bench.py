"""Check the passive ToF sensor against the known static bench dimensions."""

import csv
import json
from pathlib import Path
import statistics
import sys


def audit(directory):
    result = {}
    for name, expected in (("deck", .30), ("floor", .50), ("near", .01)):
        with (directory / f"{name}.csv").open() as stream:
            rows = [q for q in csv.DictReader(stream) if q.get("valid") in ("0", "1")]
        stable = rows[5:]
        nominal = statistics.median(float(q["range_m"]) for q in stable)
        in_range = sum(q["valid"] == "1" for q in stable)
        qualified = sum(q["valid"] == "1" and abs(float(q["range_m"])-expected)<=.005 for q in stable)
        # A target inside the blind region may be clipped and leave a
        # farther surface in the ray. Its value can itself be in range.
        passed = len(stable) >= 10 and (qualified==0 if name=="near" else qualified==len(stable))
        result[name] = dict(median_m=nominal, expected_m=expected, in_range=in_range,
                            qualified=qualified, samples=len(stable), passed=passed)
    return dict(passed=all(q["passed"] for q in result.values()), results=result)


if __name__ == "__main__":
    result = audit(Path(sys.argv[1]))
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["passed"] else 1)
