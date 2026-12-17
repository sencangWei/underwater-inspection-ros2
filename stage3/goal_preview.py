"""Read-only local waypoint inspection for a closed B0 archive."""
import json
import sqlite3
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import cv2
import numpy as np

from risk_route import plan


def route(grid, goal):
    point = np.asarray(goal, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0:
        raise ValueError('invalid waypoint')
    result, _ = plan(grid, grid['body'], point * [1, 1, -1], block_suspects=True)
    return result


def motion_at(folder, stamp):
    """Use local NED position differences to avoid mixing body and world velocities."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    bag = folder / 'raw/raw_0.db3'
    if not bag.exists():
        return None
    db = sqlite3.connect(bag.resolve().as_uri() + '?immutable=1', uri=True)
    try:
        latest = None
        for data, in db.execute(
                "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics "
                "WHERE name='/stage2/feedback/odometry') ORDER BY id DESC"):
            msg = deserialize_message(data, Odometry)
            t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if t > stamp or msg.header.frame_id != 'local_ned':
                continue
            pos = msg.pose.pose.position
            xyz = np.array([pos.x, pos.y, pos.z])
            if latest is None:
                if stamp - t > 250_000_000:
                    return None
                latest = t, xyz, msg.pose.pose.orientation
            end, point, q = latest
            dt = (end - t) / 1e9
            if dt > .5:
                return None
            if dt >= .2:
                vx, vy, vz = (point - xyz) / dt
                pitch = np.arcsin(np.clip(2*(q.w*q.y - q.z*q.x), -1, 1))
                roll = np.arctan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x**2 + q.y**2))
                return dict(speed=np.hypot(vx, vy), vertical=-vz, pitch=np.degrees(pitch),
                            roll=np.degrees(roll), age_ms=(stamp-end)/1e6, window_s=dt)
    finally:
        db.close()


def archive(folder):
    if not json.loads((folder / 'summary.json').read_text())['completed']:
        raise ValueError('A completed survey is required')
    with np.load(folder / 'detour.npz') as data:
        grid = dict(data)
    origin = grid['origin']
    step = float(grid['resolution'])
    limit = origin + step * np.array(grid['state'].shape)
    track = []
    camera = None
    frames = sorted((folder / 'stereo_cloud').glob('*.npz'), key=lambda f: int(f.stem))
    for frame in frames:
        if int(frame.stem) > int(grid['stamp']):
            break
        with np.load(frame) as data:
            if str(data['epoch']) == str(grid['epoch']):
                track.append(data['body_xyz'].tolist())
                camera = frame
    if camera is None:
        raise ValueError('No matching camera frame for this map')
    with np.load(camera) as data:
        image = cv2.imencode('.jpg', data['gray'])[1].tobytes()
    meta = dict(motion=motion_at(folder, int(grid['stamp'])),
                body=grid['body'].tolist(), front=grid['front'].tolist(),
                origin=origin.tolist(), limit=limit.tolist(), step=step,
                shape=list(grid['state'].shape), track=track, run=folder.name.split('_')[-1],
                age=round((int(grid['stamp']) - int(camera.stem)) / 1e9, 2))
    return grid, {
        '/': ('text/html; charset=utf-8', Path(__file__).with_suffix('.html').read_bytes()),
        '/frame.jpg': ('image/jpeg', image),
        '/grid': ('application/octet-stream', grid['state'].astype('i1').tobytes()),
        '/scene': ('application/json', json.dumps(meta).encode()),
    }


class Preview(BaseHTTPRequestHandler):
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path == '/route':
            try:
                result = route(self.server.grid, url.query.split(','))
            except ValueError:
                return self.send_error(400)
            mime, body = 'application/json', json.dumps(result).encode()
        elif url.path in self.server.assets:
            mime, body = self.server.assets[url.path]
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)


if __name__ == '__main__':
    with ThreadingHTTPServer(('127.0.0.1', 18752), Preview) as server:
        server.grid, server.assets = archive(Path(sys.argv[1]))
        print('B0 map ready at http://127.0.0.1:18752', flush=True)
        server.serve_forever()
