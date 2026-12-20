"""Level-tray pose estimation using the two fiducials and calibrated camera only."""

from math import atan2, cos, sin

import numpy as np

from carrier_scene import GRIPS, MARKERS, SIDE
from simulation import TAGS


def rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def locate(detections, camera_in_base, K=None):
    """Use only pixel-derived tag centres, extrinsics and the level tray geometry."""
    if not all(tag in detections for tag in TAGS):
        raise ValueError("需要同时看到 17、27 两个标记")
    if not all(0 <= detections[t]["reprojection_rms_px"] <= 1 for t in TAGS):
        raise ValueError("重投影误差超过 1 px")
    points = np.array([(camera_in_base @ detections[t]["T_camera_tag"])[:3, 3] for t in TAGS])
    delta = points[1] - points[0]
    if (
        not np.isfinite(points).all()
        or abs(delta[2]) > 0.002
        or abs(np.linalg.norm(delta) - np.linalg.norm(MARKERS[1] - MARKERS[0])) > 0.002
    ):
        raise ValueError("双标记间距或高度不一致")
    yaw = atan2(delta[1], delta[0])
    origin = points.mean(axis=0) - rotation(yaw) @ MARKERS.mean(axis=0)
    if K is not None:
        pixels = np.vstack([detections[t]["corners_px"] for t in TAGS])
        origin, yaw = refine(origin, yaw, camera_in_base, K, pixels)
    return origin, yaw


# ArUco top-left first, in the plane of the two printed faces.
CORNERS = np.vstack(
    [m + SIDE / 2 * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) for m in MARKERS]
)


def refine(centre, yaw, extrinsic, K, pixels):
    """Jointly minimize eight corner reprojection errors in XYZ and yaw.

    This avoids magnifying independent PnP depth noise over the 340 mm span.
    The Jacobian is that of the perspective divide composed with rigid yaw.
    """
    if pixels.shape != (8, 2) or not np.isfinite(pixels).all():
        raise ValueError("角点无效")
    projection = K @ extrinsic[:3, :3].T
    for _ in range(4):
        offsets = CORNERS @ rotation(yaw).T
        h = (centre + offsets - extrinsic[:3, 3]) @ projection.T
        if np.any(h[:, 2] <= 0):
            raise ValueError("标记不在相机前方")
        xy = h[:, :2] / h[:, 2:]
        jac = (projection[:2] - xy[:, :, None] * projection[2]) / h[:, 2:, None]
        spin = jac[:, :, 1] * offsets[:, :1] - jac[:, :, 0] * offsets[:, 1:2]
        A = np.column_stack((jac.reshape(-1, 3), spin.ravel()))
        delta, _, rank, _ = np.linalg.lstsq(A, (pixels - xy).ravel(), rcond=None)
        if rank < 4:
            raise ValueError("标记几何退化")
        centre = centre + delta[:3]
        yaw += delta[3]
        if np.linalg.norm(delta) < 1e-9:
            break
    if np.sqrt(np.mean(np.sum((pixels - xy) ** 2, axis=1))) > 1:
        raise ValueError("两个标记的角点不一致")
    return centre, yaw


def displacement(pose, other):
    """Largest displacement of either insert, including yaw-induced motion."""
    centre, yaw = pose
    old, old_yaw = other
    change = centre - old + GRIPS @ (rotation(yaw) - rotation(old_yaw)).T
    return float(np.max(np.linalg.norm(change, axis=1)))
