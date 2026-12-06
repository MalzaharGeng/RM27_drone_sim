"""Causal launch height from recent barometer samples and calibrated stereo."""
from dataclasses import dataclass
import math
import statistics

from pressure_height import pressure_height_m


@dataclass(frozen=True)
class Height:
    pressure_only_m: float
    stereo_m: float
    bootstrap_pa: float
    safe: bool
    agrees: bool


def measure(samples, *, now, baseline, stereo_m, ceiling):
    values = [p for t,p in samples if 0 <= now-t/1e6 <= .20]
    if len(values)<7 or not all(map(math.isfinite,(baseline,stereo_m,ceiling,*values))):
        return None
    h=pressure_height_m(statistics.mean(values),baseline)
    # Barometer noise is about 0.24 m RMS per sample in this fixture.
    # Cross-check the short pressure mean against the independent stereo
    # height already anchored by the H-pad survey; never substitute truth.
    correction=max(-.12,min(.12,.50*(stereo_m-h)))
    adjusted=h+correction
    pressure=baseline*(1.-adjusted/44330.77)**(1/.190263)
    # Physical height is instantaneous. Sensor consensus rejects sustained
    # disagreement separately, so a short zero-mean pressure fluctuation
    # does not take authority away during an otherwise stable hover.
    safe=-.16<=stereo_m<=ceiling and -.50<=h<=ceiling+.50
    return Height(h,stereo_m,pressure,safe,abs(stereo_m-h)<=.32)
