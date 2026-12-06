"""Pressure-only relative altitude; a grounded baseline is required."""
import math


def pressure_height_m(pressure_pa, ground_pressure_pa):
    if not all(math.isfinite(p) and 70_000 < p < 120_000 for p in (pressure_pa,ground_pressure_pa)):
        raise ValueError("pressure input outside operating range")
    return 44330.77 * (-math.expm1(.190263 * math.log(pressure_pa/ground_pressure_pa)))
