"""Publish current B0 native mapping products, without commanding the simulator."""
import json
import time
from pathlib import Path
from zipfile import BadZipFile
import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA

VOXEL = 0.04           # accumulated map resolution [m]
PUBLISH_PERIOD = 0.35   # seconds between cloud publishes
PACKET_STRIDE_POINTS = 400

rclpy.init()
node = rclpy.create_node('b0_map_bridge')
cloud = node.create_publisher(PointCloud2, '/b0/cloud', 1)
vox = node.create_publisher(Marker, '/b0/occupied', 1)
notes = node.create_publisher(Marker, '/b0/map_status', 1)
logs = Path('/logs')
previous = None
chunks = []       # list of (xyz float32 Nx3, colour uint32 N)
seen = set()
last = None
updated = 0.0
epoch = None
last_publish = 0.0
cached = None     # (width, data bytes) of the last voxel-filtered cloud
cube_acc = {}     # accumulated occupied cells, never removed
cube_marker = None
last_cube_pub = 0.0


def add_points(xyz, colors):
    chunks.append((xyz.astype('<f4'), colors.astype('<u4')))


def build_cloud():
    """Voxel-filter every chunk once; cache until new data arrives."""
    global cached
    if not chunks:
        return None
    xyz = np.concatenate([c[0] for c in chunks])
    col = np.concatenate([c[1] for c in chunks])
    keys = np.floor(xyz / VOXEL).astype(np.int64)
    hashed = keys[:, 0] * 1000003 + keys[:, 1] * 1000033 + keys[:, 2] * 1000037
    _, idx = np.unique(hashed, return_index=True)
    pts = np.zeros((len(idx), 4), dtype='<f4')
    pts[:, :3] = xyz[idx]
    pts.view('u4')[:, 3] = col[idx]
    cached = (len(idx), pts.tobytes())
    return cached


while rclpy.ok():
    try:
        n = (logs / 'current-manual').read_text().strip()
        run = Path('/runs') / ('B0_svin2_rear_pillar_survey_' + n)
        if not run.exists():
            run = Path(str(run) + '_failed')
        if n != previous:
            previous = n
            chunks.clear()
            seen.clear()
            last = None
            updated = 0.0
            epoch = None
            cached = None
            cube_acc.clear()
            cube_marker = None
        marker = Marker()
        marker.header.frame_id = 'stage3_odom'
        marker.header.stamp = node.get_clock().now().to_msg()
        marker.pose.orientation.w = 1.
        marker.type = Marker.TEXT_VIEW_FACING
        marker.pose.position.z = -.45
        marker.scale.z = .12
        marker.color = ColorRGBA(r=1., g=.7, b=.22, a=1.)
        try:
            state = json.loads((logs / f'manual-{n}' / 'state').read_bytes())
            valid = time.monotonic() - state['time'] < .75 and state.get('tracking', True)
        except (OSError, ValueError):
            valid = False
        valid = valid and (run / 'detour.npz').exists()
        centers = ()
        step = VOXEL
        stamp = 0
        if (run / 'detour.npz').exists():
            with np.load(run / 'detour.npz') as grid:
                stamp = int(grid['stamp'])
                if str(grid['epoch']) != epoch:
                    epoch = str(grid['epoch'])
                    chunks.clear()
                    seen.clear()
                    cached = None
                    cube_acc.clear()
                    cube_marker = None
                if stamp != last:
                    last = stamp
                    updated = time.monotonic()
                step = float(grid['resolution'])
                centers = grid['origin'] + (np.argwhere(grid['state'] == 1) + .5) * step
        live = time.monotonic() - updated < 2.0
        marker.text = (f'B0 / {n}   ' + ('LIVE' if live else 'WAITING FOR MAP')
                       + ('' if valid else '   VIO stale'))
        if live:
            marker.color = ColorRGBA(r=.25, g=1., b=.77, a=1.)
        notes.publish(marker)
        gained = False
        for sub in ('stereo_cloud', 'fls_cloud'):
            paths = sorted((run / sub).glob('[0-9]*.npz'), key=lambda p: int(p.stem))
            newest = int(paths[-1].stem) if paths else 0
            cut = newest - 60_000_000_000
            for path in [p for p in paths
                         if p not in seen and cut <= int(p.stem) <= stamp][-400:]:
                with np.load(path) as packet:
                    if str(packet['epoch']) == epoch and len(packet['xyz']):
                        stride = max(1, len(packet['xyz']) // PACKET_STRIDE_POINTS)
                        xyz = packet['xyz'][::stride]
                        if sub == 'stereo_cloud':
                            rgb = packet['rgb'][::stride].astype('u4')
                            colors = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
                        else:
                            colors = np.full(len(xyz), 0xFFAD35, dtype='u4')
                        add_points(xyz, colors)
                        gained = True
                seen.add(path)
        if gained:
            cached = None
        if time.monotonic() - last_publish >= PUBLISH_PERIOD:
            if cached is None:
                build_cloud()
            if cached:
                msg = PointCloud2()
                msg.header = marker.header
                msg.height = 1
                msg.width = cached[0]
                msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32,
                                         count=1) for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
                msg.point_step = 16
                msg.row_step = 16 * msg.width
                msg.data = cached[1]
                cloud.publish(msg)
                last_publish = time.monotonic()
        for x, y, z in centers:
            key = (int(round(x / step)), int(round(y / step)), int(round(z / step)))
            if key not in cube_acc:
                cube_acc[key] = (float(x), float(y), float(z))
        if cube_acc and time.monotonic() - last_cube_pub >= 2.0:
            if cube_marker is None:
                cube_marker = Marker()
                cube_marker.header.frame_id = 'stage3_odom'
                cube_marker.type = Marker.CUBE_LIST
                cube_marker.pose.orientation.w = 1.
                cube_marker.color.a = 1.
            cube_marker.scale.x = cube_marker.scale.y = cube_marker.scale.z = step * .94
            for x, y, z in cube_acc.values():
                cube_marker.points.append(Point(x=x, y=y, z=z))
                v = float(np.clip((z + 4) / 3, 0, 1))
                cube_marker.colors.append(ColorRGBA(r=max(.12, 2 * v - 1), g=1. - abs(v - .5),
                                                    b=min(1., 2. - 2 * v), a=1.))
            cube_marker.header.stamp = marker.header.stamp
            vox.publish(cube_marker)
            last_cube_pub = time.monotonic()
    except (OSError, ValueError, BadZipFile, KeyError) as e:
        print(e, flush=True)
    finally:
        time.sleep(0.5)