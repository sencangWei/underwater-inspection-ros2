"""Opt-in B0 simulation only. Apply a bounded correction to the pilot's XY copy."""
import hashlib
import json
from pathlib import Path
import socket

import numpy as np


def endpoint(run):
    # Linux abstract socket, unique to this run and removed on process exit.
    digest = hashlib.sha256(str(Path(run).resolve()).encode()).hexdigest()
    return b'\0b0-pillar-' + digest.encode()


def command(row, epoch):
    return json.dumps(dict(stamp=row['stamp'], epoch=epoch, shift_m=row['shift_m'],
                           gate=row['gate']), allow_nan=False).encode()


class Correction:
    def __init__(self):
        self.stamp = 0
        self.epoch = None
        self.xy = np.zeros(2)

    def accept(self, packet, epoch, tick):
        try:
            row = json.loads(packet)
            stamp, shift = row['stamp'], row['shift_m']
            if (not epoch or row['epoch'] != epoch or type(stamp) is not int
                    or stamp <= self.stamp or not 0 <= tick-stamp <= 600_000_000
                    or row['gate'] not in ('confirmed','warming','deadband','inconsistent','unverified')
                    or not isinstance(shift, list) or len(shift) != 2
                    or not all(type(x) in (float, int) for x in shift)):
                return False
            xy = np.array(shift, dtype=float) * [1., -1.]  # map to local NED
        except (ValueError, KeyError, TypeError, OverflowError):
            return False
        if not np.isfinite(xy).all() or np.linalg.norm(xy) > .030001:
            return False
        # A lost packet cannot authorize a larger step. Subsequent packets
        # must converge to within one guarded increment to rejoin.
        if np.linalg.norm(xy-self.value(epoch, tick)) > .005001:
            return False
        self.stamp, self.epoch, self.xy = stamp, epoch, xy
        return True

    def value(self, epoch, tick):
        if self.epoch == epoch and 0 <= tick-self.stamp <= 1_600_000_000:
            return self.xy
        return np.zeros(2)

    def for_pilot(self, epoch, tick, elapsed):
        xy = self.value(epoch, tick)
        # Fade by mission time, never by the latest packet's age: another
        # scan during the fade must not reset its gain.
        return xy * min(1., max(0., (204.-elapsed)/2.))



def configure(node, run, corridor):
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sock.bind(endpoint(run))
    original = node.position.compute_control
    state = Correction()
    last_logged = None

    def controlled(target, pose, velocity, dt):
        nonlocal last_logged
        if node.started is None:
            return original(target, pose, velocity, dt)
        elapsed = (node.tick-node.started)*1e-9
        if not 120 <= elapsed < 209 or node.loss_count or node.finished is not None:
            return original(target, pose, velocity, dt)
        sample = node.admitted()
        if sample is None:
            return original(target, pose, velocity, dt)
        measured, _, chosen = sample
        epoch = node.health[chosen].get('clock_map_id')
        for _ in range(4):
            try:
                packet = sock.recv(1024)
            except BlockingIOError:
                break
            if not state.accept(packet, epoch, node.tick):
                node.report('pillar_guard_rejected')
        correction = state.for_pilot(epoch, node.tick, elapsed)
        adjusted = measured.copy()
        adjusted[:2] += correction
        if not corridor(node.anchor, adjusted):
            correction = np.zeros(2)
        # Never mutate admitted odometry, reference, pressure or map inputs.
        control_pose = pose.copy()
        control_pose[:2] += correction
        key = (chosen, state.stamp, *correction)
        if last_logged != key:
            node.report('pillar_control_xy', pose_ns=int(chosen), scan_ns=state.stamp,
                        correction_ned_m=correction.tolist(), input_xy_m=control_pose[:2].tolist())
            last_logged = key
        return original(target, control_pose, velocity, dt)

    node.position.compute_control = controlled
