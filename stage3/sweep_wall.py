"""Opt-in B0 wall-normal tracking and bounded pilot feedback, in sweep map axes."""
import numpy as np

TOPIC = '/stage3/pillar/wall_translation'
MAX_SHIFT = .18
MAX_STEP = .015


class WallTrack:
    """Learn one vertical plane from the first sweep. No nominal plane or range."""
    def __init__(self):
        self.samples = []
        self.normal = None
        self.shift = np.zeros(2)
        self.history = []
        self.last = None
        self.updates = 0
        self.rejected = 0

    def observe(self, elapsed, stamp, xy):
        if xy is None or not 35 <= elapsed < 77:
            return
        if self.last is not None and stamp <= self.last:
            return
        if self.last is not None and stamp-self.last > 800_000_000:
            self.history.clear()
        self.last = stamp
        if elapsed < 46:
            self.samples.append(xy)
            return
        if self.normal is None:
            if len(self.samples) < 12:
                return
            pts = np.asarray(self.samples)
            center = pts.mean(axis=0)
            _, _, axes = np.linalg.svd(pts-center, full_matrices=False)
            tangent, normal = axes
            along = (pts-center) @ tangent
            if (np.ptp(along) < .65 or abs(normal[1]) < .95
                    or np.percentile(abs((pts-center) @ normal), 95) > .025):
                return
            self.normal = normal
            self.center = center
            self.tangent = tangent
            self.bounds = (along.min()-.10, along.max()+.10)
        along = (xy-self.center) @ self.tangent
        residual = (self.center-xy) @ self.normal
        if not self.bounds[0] <= along <= self.bounds[1] or abs(residual) > MAX_SHIFT:
            self.rejected += 1
            self.history.clear()
            return
        self.history = (self.history + [residual])[-3:]
        if len(self.history) < 3 or np.ptp(self.history) > .09:
            return
        innovation = np.median(self.history) - self.shift @ self.normal
        self.shift += self.normal * np.clip(.6*innovation, -MAX_STEP, MAX_STEP)
        self.updates += 1


def configure(node, corridor):
    """Only the dedicated B0 pilot consumes this independent wall estimate."""
    from geometry_msgs.msg import Vector3Stamped
    control = node.position.compute_control
    last = None
    shift = np.zeros(2)
    epoch = None

    def receive(msg):
        nonlocal last, epoch
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if (not msg.header.frame_id or not 0 <= node.tick-stamp <= 800_000_000
                or (last is not None and (stamp <= last or epoch != msg.header.frame_id))):
            return
        value = np.array([msg.vector.x, -msg.vector.y])
        if (not np.isfinite(value).all() or np.linalg.norm(value) > MAX_SHIFT+1e-6
                or np.linalg.norm(value-shift) > MAX_STEP+1e-6):
            return
        epoch = msg.header.frame_id
        last = stamp
        shift[:] = value
        node.report("sweep_wall_control", scan_ns=stamp, shift_ned=value.tolist())

    node.create_subscription(Vector3Stamped, TOPIC, receive, 8)

    def controlled(target, pose, velocity, dt):
        sample = node.admitted()
        if last is not None and sample and node.health[sample[2]].get('clock_map_id') == epoch:
            # The frozen translation defines the map origin after leaving the wall.
            adjusted = sample[0].copy()
            adjusted[:2] += shift
            if corridor(node.anchor, adjusted):
                pose = pose.copy()
                pose[:2] += shift
        return control(target, pose, velocity, dt)

    node.position.compute_control = controlled
