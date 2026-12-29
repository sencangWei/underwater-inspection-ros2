"""Rebuild the B0 display layer from a closed stereo RTAB database in stage3_odom."""
import argparse
from pathlib import Path
import sqlite3
import sys

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'stage3'))
from global_display_cloud import DisplayCloud, POINT, write_ply
from local_mapping_odom import FLIP
from probability_map import ProbabilityMap
from reconstruct_stereo_surface import cloud_xyz, stereo_depth, stereo_matcher
from stereo_rig import read_stereo_rig


def export(run, output):
    if output.exists():
        raise FileExistsError(output)
    bag = run / 'raw/raw_0.db3'
    graph = run / 'rtabmap.db'
    if not (run/'raw/metadata.yaml').exists() or any(Path(str(p)+'-wal').exists() for p in (graph, bag)):
        raise ValueError('use a closed B0 run')
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        raw, = db.execute('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                          'WHERE t.name=? LIMIT 1', ('/stage3/stereo/left/camera_info',)).fetchone()
        info = deserialize_message(raw, CameraInfo)
    k = tuple(info.p[i] for i in (0, 5, 2, 6))
    mounts, baseline = read_stereo_rig(run/'config_snapshot/robot.scn')
    rot = (FLIP * mounts['left'].rotation).as_matrix()
    offset = FLIP.apply(mounts['left'].position)
    fb = k[0]*baseline
    matcher = stereo_matcher(fb)
    cloud = DisplayCloud()
    with np.load(run/'probability_map_full.npz') as data:
        centers = data['centers']
        origin, shape = data['origin'], ProbabilityMap().shape
        hi = origin + np.asarray(shape)*float(data['step'].item()) - .02

    # Node.pose is the original odometry transform. Optimized poses belong to another frame.
    with sqlite3.connect(graph.as_uri()+'?mode=ro', uri=True) as db:
        for stamp, pose, left, right in db.execute(
                'SELECT stamp,pose,image,depth FROM Node JOIN Data USING(id) ORDER BY stamp'):
            images = [cv2.imdecode(np.frombuffer(buf, 'u1'), cv2.IMREAD_COLOR) for buf in (left, right)]
            if any(m is None or m.shape[:2] != (info.height, info.width) for m in images):
                raise ValueError('expected B0 stereo images at the calibrated resolution')
            a, b = [cv2.cvtColor(m, cv2.COLOR_BGR2RGB) for m in images]
            depth, _, _ = stereo_depth(a, b, fb, matcher)
            y, x = np.nonzero(depth[::6, ::6] > 0)
            y *= 6
            x *= 6
            sensor = cloud_xyz(depth[y, x], x, y, k)
            body = np.frombuffer(pose, '<f4').reshape(3, 4)
            xyz = ((sensor @ rot.T + offset) @ body[:, :3].T + body[:, 3]).astype('<f4')
            keep = ((xyz >= origin+.02) & (xyz <= hi)).all(axis=1)
            pts = np.zeros(keep.sum(), dtype=POINT)
            pts['xyz'] = xyz[keep]
            pts.view('u1').reshape(-1, 16)[:, 12:15] = images[0][y[keep], x[keep]]
            cloud.add(round(stamp*1e9), pts)
    result = cloud.supported(centers)
    write_ply(output, result)
    print(f'visible={len(result)} cells={len(cloud.slots)} full={cloud.full}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(4)
    export(args.run.resolve(), args.output)
