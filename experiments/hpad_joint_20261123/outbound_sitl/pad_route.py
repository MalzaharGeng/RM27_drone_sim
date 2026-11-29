"""Transfer the already-surveyed pad XY without replacing PX4's live flight anchor."""

import math

MAX_PAD_OFFSET_M = .85
MAX_ANCHOR_AGE_S = 6.


def surveyed_route_home(home, resets, record, now):
    """Validate a same-epoch pad reference; keep the actual departure altitude."""
    pad = record.get("pad_ne_m", ())
    stamp = record.get("captured_mono_s")
    epoch = record.get("resets", ())
    if (not isinstance(pad, list) or len(pad) != 2
            or not all(type(v) in (int, float) and math.isfinite(v) for v in pad)
            or type(stamp) not in (int, float) or not 0 <= now-stamp <= MAX_ANCHOR_AGE_S
            or not isinstance(epoch, list) or len(epoch) != 3
            or not all(type(counter) is int for counter in epoch)):
        raise RuntimeError("surveyed_pad_reference_invalid")
    if tuple(epoch) != tuple(resets):
        raise RuntimeError("surveyed_pad_reference_epoch_changed")
    if math.dist(home[:2], pad) > MAX_PAD_OFFSET_M:
        raise RuntimeError("surveyed_pad_reference_outside_departure_bound")
    return (*pad, home[2])
