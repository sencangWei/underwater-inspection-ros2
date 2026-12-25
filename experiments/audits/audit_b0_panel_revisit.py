"""Locate the known two-colour B0 panel in stored stereo; do not run RTAB-Map."""

import argparse
import json
import sqlite3
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import CameraInfo, Image


def stamp(msg):
    t = msg.header.stamp
    return t.sec*10**9+t.nanosec


def rows(db, topic, msg_type):
    sql = 'SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=? ORDER BY m.timestamp'
    return (deserialize_message(buf, msg_type) for (buf,) in db.execute(sql, (topic,)))


def panel(img):
    """Select a bounded green panel containing one surrounded dark valve."""
    r, g, b = np.moveaxis(img.astype(np.int16), 2, 0)
    mask = ((g-b > 30) & (g > 60) & (r < 20)).astype(np.uint8)*255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
    contours, tree = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if tree is None:
        return None
    candidates = []
    for i, c in enumerate(contours):
        if tree[0][i][3] != -1:
            continue
        x,y,w,h = cv2.boundingRect(c)
        area = cv2.contourArea(c)
        if not (area > 900 and 1.05 < w/h < 1.8 and area/(w*h) > .8
                and min(x,y,img.shape[1]-x-w,img.shape[0]-y-h) > 5):
            continue
        holes = [k for k,v in enumerate(tree[0]) if v[3] == i and .04 < cv2.contourArea(contours[k])/area < .18]
        if len(holes) != 1:
            continue
        moments = cv2.moments(contours[holes[0]])
        cx = moments['m10']/moments['m00']
        cy = moments['m01']/moments['m00']
        if abs(cx-(x+w/2)) < .15*w and abs(cy-(y+h/2)) < .15*h:
            surface = cv2.moments(c)
            candidates.append(([cx,cy], [x,y,w,h], surface['m10']/surface['m00']))
    return candidates[0] if len(candidates) == 1 else None


def detections(db, side):
    found = {}
    for msg in rows(db, f'/bluerov2/stereo/{side}/image_color', Image):
        if msg.encoding != 'rgb8' or msg.step != msg.width*3:
            raise ValueError('expected original RGB8 camera data')
        img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height,msg.width,3)
        hit = panel(img)
        if hit:
            found[stamp(msg)] = hit
    return found


def run(capture, output):
    cv2.setNumThreads(1)
    metrics = json.loads((capture/'loop_closure_metrics.json').read_text())
    origin = metrics['task_start_ns']
    db_path, = (capture/'raw').glob('*.db3')
    robot = ET.parse(capture/'config_snapshot/robot.scn')
    mounts = [robot.find(f'.//sensor[@name="camera_{side}"]/origin') for side in ('left','right')]
    left_body, right_body = [np.fromstring(m.attrib['xyz'],sep=' ') for m in mounts]
    angles, other_angles = [np.fromstring(m.attrib['rpy'],sep=' ') for m in mounts]
    if (not np.allclose(angles,other_angles) or not np.allclose((right_body-left_body)[[0,2]],0)
            or right_body[1]<=left_body[1]):
        raise ValueError('expected parallel left/right camera mounts')
    baseline = float(right_body[1]-left_body[1])
    optical_to_body = Rotation.from_euler('xyz',angles)
    valve_marker = ET.parse(capture/'config_snapshot/world.scn').find('./static[@name="valve"]/world_transform')
    valve = np.fromstring(valve_marker.attrib['xyz'],sep=' ')
    with sqlite3.connect(db_path.resolve().as_uri()+'?mode=ro',uri=True) as db:
        left, right = [detections(db,side) for side in ('left','right')]
        K = np.array(next(rows(db,'/bluerov2/stereo/left/camera_info',CameraInfo)).k).reshape(3,3)
        truth = list(rows(db,'/bluerov2/odometry',Odometry))
        local = list(rows(db,'/stage2/feedback/odometry',Odometry))
    if any(m.header.frame_id!='world_ned' for m in truth):
        raise ValueError('expected scoring-only NED odometry')

    def poses(messages):
        return (np.array([(stamp(m)-origin)/1e9 for m in messages]),
                np.array([[p.x,p.y,p.z] for m in messages for p in [m.pose.pose.position]]),
                Rotation.from_quat([[q.x,q.y,q.z,q.w] for m in messages for q in [m.pose.pose.orientation]]))
    t, p, q = poses(truth)
    lt, lp, lq = poses(local)
    world_rot, local_rot = Slerp(t,q), Slerp(lt,lq)
    out = []
    for tick in sorted(left.keys() & right.keys()):
        elapsed = (tick-origin)/1e9
        if not max(t[0],lt[0],0.) <= elapsed <= min(t[-1],lt[-1],(metrics['task_end_ns']-origin)/1e9):
            continue
        (a, box_a, panel_x_a), (b, box_b, panel_x_b) = left[tick], right[tick]
        gap = a[0]-b[0]
        panel_gap = panel_x_a-panel_x_b
        # Panel and valve are nearly coplanar at inspection range. Check their
        # disparity before any world-pose evaluation to reject particle holes.
        if abs(a[1]-b[1]) > 2 or not 2 < gap < 30 or abs(gap-panel_gap) > .55:
            continue
        depth = K[0,0]*baseline/gap
        camera = depth*np.linalg.solve(K,[*a,1.])
        body = optical_to_body.apply(camera)+left_body
        pos = np.array([np.interp(elapsed,t,c) for c in p.T])
        local_pos = [np.interp(elapsed,lt,c) for c in lp.T]
        att = world_rot(elapsed)
        world = pos+att.apply(body)
        out.append(dict(source_ns=tick,task_s=elapsed,left_valve_uv=a,right_valve_uv=b,
                        left_panel_xywh=box_a,right_panel_xywh=box_b,disparity_px=gap,
                        panel_disparity_px=panel_gap,
                        world_valve_ned_offline_m=world.tolist(),
                        world_error_offline_m=float(np.linalg.norm(world-valve)),
                        vehicle_ned_offline_m=pos.tolist(),vehicle_yaw_ned_offline_deg=att.as_euler('xyz',degrees=True)[2],
                        vehicle_local_m=local_pos,vehicle_local_yaw_deg=local_rot(elapsed).as_euler('xyz',degrees=True)[2]))
    if not out:
        raise ValueError('no consistent detections in the recorded task segment')
    output.parent.mkdir(parents=True,exist_ok=True)
    data = dict(scope='known simulation panel geometry diagnostic, no RTAB acceptance; truth only scores stereo',
                source=str(capture),baseline_m=baseline,fx_px=K[0,0],scene_valve_center_ned_m=valve.tolist(),
                task_s_span=[out[0]['task_s'],out[-1]['task_s']],pairs=len(out),
                median_world_error_m=float(np.median([r['world_error_offline_m'] for r in out])),
                observations=out)
    with output.open('x') as stream:
        json.dump(data,stream,indent=2,allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    run(args.capture.resolve(),args.output.resolve())
