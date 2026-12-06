"""Return-facing sign geometry and exact-stamp stereo translation."""
import cv2
import numpy as np

# Frozen world: rm27_hangar_apriltags/upright_sign_tag_rear.
# The other ID 1 sign faces the opposite way, at a different position.
REAR_IDENTITY = "hpad_rear_id1"
REAR_CENTER = np.array([12.776262, 7.032968, 2.075])
REAR_AXES = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
BASELINE = np.array([.05, 0., 0.])
CORNERS = .072 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])


def rear_stereo(left, right, k, optical_to_body, left_arm, body_to_enu):
    """Solve an overdetermined translation with the exposure-time attitude."""
    if not all(np.isfinite(m).all() for m in (left, right, body_to_enu)):
        return None
    optical_to_enu = body_to_enu @ optical_to_body
    offsets = CORNERS @ (optical_to_enu.T @ REAR_AXES).T
    a = np.tile(np.eye(3)[:2], (8, 1))
    rhs = []
    for i, (pix, arm) in enumerate(((left, 0.), (right, BASELINE))):
        q = offsets - arm
        uv = cv2.undistortPoints(pix.reshape(-1, 1, 2), k, None).reshape(-1, 2)
        a[8*i:8*i+8, 2] = -uv.ravel()
        rhs.extend((uv*q[:, 2:3]-q[:, :2]).ravel())
    t, _, rank, _ = np.linalg.lstsq(a, rhs, rcond=None)
    if rank != 3 or not 1.0 <= t[2] <= 4.6:
        return None
    camera = REAR_CENTER - optical_to_enu @ t
    if camera[0] <= REAR_CENTER[0]:
        return None
    residual = []
    for pix, arm in ((left, 0.), (right, BASELINE)):
        corners = (offsets+t-arm) @ k.T
        if min(corners[:, 2]) <= 0.:
            return None
        residual.append(float(np.sqrt(np.mean(np.sum((corners[:, :2]/corners[:, 2:3]-pix)**2, axis=1)))))
    if max(residual) > 1.1:
        return None
    # Opposite stereo ordering and low-disparity lookalikes must not supply range.
    disparity = left[:, 0]-right[:, 0]
    if not np.all(disparity > 3.) or abs(np.median(disparity)-k[0, 0]*BASELINE[0]/t[2]) > .9:
        return None
    return camera-body_to_enu @ left_arm, tuple(residual)
