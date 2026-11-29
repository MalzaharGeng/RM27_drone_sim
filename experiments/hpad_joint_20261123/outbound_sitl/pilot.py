"""One launch, then finish with the existing pilot's LAND → LANDED → DONE."""
import importlib.util
from pathlib import Path


def main():
    lift_file = Path(__file__).resolve().parents[1] / "right_brake/r3/pilot.py"
    spec = importlib.util.spec_from_file_location("outbound_lift", lift_file)
    lift = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lift)
    base = lift.mod.base.base
    base.Pilot = lift.LiftPilot
    return base.main()


if __name__ == "__main__":
    raise SystemExit(main())
