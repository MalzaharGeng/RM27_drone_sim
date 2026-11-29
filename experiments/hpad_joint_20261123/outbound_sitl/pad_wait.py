"""Horizontal pad holding before VIO readiness, after excitation has stopped."""

import math


def pad_wait_active(state, *, armed, altitude, stop_since, stop_reason, vio_ready):
    return (state == "EXCITE" and armed and altitude and not vio_ready
            and stop_since is not None and stop_reason == "max_duration_pause")


def wait_sticks(observation, clock_us):
    """Return bounded roll/pitch corrections, or None without a usable down view."""
    if not observation or clock_us is None or observation.get("camera") != "down":
        return None
    age = clock_us - observation["exposure_us"]
    vel = observation.get("velocity")
    yaw = observation["yaw"]
    if (not 0 <= age <= 200_000 or vel is None or not math.isfinite(yaw)
            or not all(math.isfinite(v) for v in vel)):
        return None
    e, n = (p-o for p, o in zip(observation["xyz"][:2], observation["origin"][:2]))
    ve, vn = vel[:2]
    if not all(math.isfinite(v) for v in (e, n)) or math.hypot(e, n) > .65 or math.hypot(ve, vn) > .55:
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    forward, right = c*e+s*n, s*e-c*n
    vf, vr = c*ve+s*vn, s*ve-c*vn
    # Retain the excitation profile's 0.13 m offset toward the open side.
    roll = round(max(-85., min(155., 190.*(.13-right)-325.*vr)))
    pitch = round(max(-150., min(150., -190.*forward-325.*vf)))
    return roll, pitch
