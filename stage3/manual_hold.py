"""Measure the release point in the current body frame without global odometry."""
import cv2
import numpy as np


def gray(msg):
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding == 'mono8':
        image = data[:, :msg.width]
    else:
        code = {'rgb8': cv2.COLOR_RGB2GRAY, 'bgr8': cv2.COLOR_BGR2GRAY}[msg.encoding]
        image = cv2.cvtColor(data[:, :msg.width*3].reshape(msg.height, msg.width, 3), code)
    return cv2.GaussianBlur(cv2.min(image, cv2.add(cv2.medianBlur(image, 5), 8)), (5, 5), 1)


def track(a, b, points):
    q, ok, _ = cv2.calcOpticalFlowPyrLK(a, b, points, None)
    back, good, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None)
    return q, (ok & good).ravel().astype(bool) & (np.linalg.norm(back-points, axis=1) < 1.)


def anchor(left, right, k, baseline):
    points = cv2.goodFeaturesToTrack(left, 450, .005, 12)
    if points is None or len(points) < 16:
        return None
    points = points.reshape(-1, 2)
    q, ok = track(left, right, points)
    d = points[:, 0] - q[:, 0]
    ok &= (abs(points[:, 1]-q[:, 1]) < 1.5) & (d > 4) & (d < k[0, 0]*baseline/.5)
    if ok.sum() < 16:
        return None
    uv = points[ok]
    rays = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(k).T
    return left, uv, np.ascontiguousarray(rays * (k[0, 0]*baseline/d[ok, None]))


def displacement(ref, current, k, mount):
    left, points, xyz = ref
    q, mask = track(left, current, points)
    if mask.sum() < 12:
        return None
    ok, rv, tv, indices = cv2.solvePnPRansac(
        xyz[mask], q[mask], k, None, reprojectionError=2., iterationsCount=100)
    if not ok or len(indices) < max(12, .6*mask.sum()):
        return None
    if (np.ptp(q[mask][indices.ravel()], axis=0) < 60).any():
        return None
    # X_now = R X_release + t. Transform the body origin, including the camera offset.
    rot = cv2.Rodrigues(rv)[0]
    lever = mount.rotation.inv().apply(mount.position)
    delta = mount.rotation.apply(tv.ravel() - rot @ lever) + mount.position
    if np.isfinite(delta).all() and np.linalg.norm(delta) <= .6:
        return float(delta[0]), float(delta[1]), len(indices)


def corroborated(previous, stamp, delta):
    """Require a second, consistent observation before allowing a return thrust."""
    x, y, _ = delta
    if np.hypot(x, y) <= .12:
        return True
    if previous is None:
        return False
    last, (px, py, _) = previous
    return (0 < stamp-last <= 250_000_000 and np.hypot(px, py) > .12
            and np.hypot(x-px, y-py) <= .06)
