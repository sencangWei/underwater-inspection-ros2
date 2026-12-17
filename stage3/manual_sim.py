"""Local Stonefish manual position targets. No hardware interface."""
import json
import time
from pathlib import Path
import numpy as np

BUS = Path('/manual')


def advance(target, pose, axes, dt, released):
    if released:
        return pose.copy()
    f, r, d, turn = axes
    c, s = np.cos(pose[3]), np.sin(pose[3])
    delta = np.array([.10*(c*f-s*r), .10*(s*f+c*r), .07*d, .20*turn])
    q = target + delta * dt
    q[3] = pose[3] + (q[3]-pose[3]+np.pi) % (2*np.pi) - np.pi
    return pose + np.clip(q-pose, -.12, .12)


def configure(node):
    import pilot
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from pillar_corner_ranges import TOPICS, nearest
    from native_fls.motion_guard import CORNER_NS
    corners = {}
    def receive(msg, key):
        t = msg.header.stamp
        try:
            corners[key] = (t.sec*10**9+t.nanosec, nearest(msg,key))
        except ValueError:
            corners.pop(key,None)
    for key,topic in TOPICS.items():
        node.create_subscription(LaserScan,topic,lambda m,k=key:receive(m,k),qos_profile_sensor_data)
    last = last_write = 0
    active = False
    target = None
    def manual(anchor, elapsed):
        nonlocal last, last_write, active, target
        if target is None:
            target = anchor.copy()
        now = time.monotonic()
        dt = min(.1, max(0., (node.tick-last)*1e-9))
        last = node.tick
        sample = node.admitted()
        if sample is None or node.loss or not node.pressure:
            active = True
            return target.copy()
        state,vel,_ = sample
        pose = np.array([state[0],state[1],node.pressure[1],state[5]])
        nearby = len(corners)!=4 or any(not 0<=node.tick-t<=CORNER_NS or
                  (r is not None and r<.60) for t,r in corners.values())
        try:
            cmd = json.loads((BUS/'command').read_bytes())
        except FileNotFoundError:
            cmd = [0,0,0,0,0]
        valid = 0<=now-cmd[0]<.40 and 0<=node.tick-node.pressure[0]<=pilot.DEPTH_AGE_NS
        axes = cmd[1:] if valid and not nearby else [0]*4
        moving = any(axes)
        if moving or active:
            target = advance(target,pose,axes,dt,not moving)
            target[:3] = anchor[:3]+np.clip(target[:3]-anchor[:3],[-.6,-.7,-.65],[1.95,.7,.45])
        active = moving
        if now-last_write>.10:
            last_write = now
            data = dict(time=now, pose=pose.tolist(), target=target.tolist(), axes=axes, blocked=nearby,
                        speed=np.hypot(*vel[:2]), vertical=-node.pressure_velocity,
                        pitch=np.degrees(state[4]), roll=np.degrees(state[3]), elapsed=elapsed)
            (BUS/'temp').write_text(json.dumps(data))
            (BUS/'temp').replace(BUS/'state')
        return target.copy()
    pilot.reference = manual
    if (BUS/'native').exists():
        # Manual Stonefish demonstration only. Keep the qualified startup,
        # contact abort, clock, depth and range checks. No autonomous mission.
        original = node.timer.callback
        set_depth = None
        inhibited = False
        last_action = None
        last_pose = None
        def direct():
            nonlocal set_depth, inhibited, last_write, last_action, last_pose
            if node.exit_code is not None:
                return
            if node.started is None:
                original()
                return
            now = time.monotonic()
            if node.bad_clock or now-node.wall_tick>.5:
                node.send()
                inhibited = True
                return
            if node.tick == node.prev:
                return
            dt = min(.1,(node.tick-node.prev)*1e-9)
            node.prev = node.tick
            if not node.pressure or not 0<=node.tick-node.pressure[0]<=pilot.DEPTH_AGE_NS or now-node.pressure[2]>.5:
                node.send()
                inhibited = True
                return
            depth = node.pressure[1]
            if set_depth is None:
                set_depth = depth
            blocked = len(corners)!=4 or any(not 0<=node.tick-t<=CORNER_NS or
                      (r is not None and r<.60) for t,r in corners.values())
            try:
                cmd = json.loads((BUS/'command').read_bytes())
            except FileNotFoundError:
                cmd = [0,0,0,0,0]
            fresh = 0<=now-cmd[0]<.35
            if fresh and not blocked:
                inhibited = False
            if blocked:
                inhibited = True
            axes = cmd[1:] if fresh and not inhibited else [0]*4
            f,r,d,yaw = axes
            try:
                speed=float((BUS/'speed').read_text())
            except (OSError,ValueError):
                speed=8.0
            speed=float(np.clip(speed,.2,20.))
            set_depth = float(np.clip(set_depth+.08*min(speed,6.)*d*dt,node.anchor[2]-.65,node.anchor[2]+.45))
            error = set_depth-depth
            node.z_integral = float(np.clip(node.z_integral+error*dt,-.6,.6))
            z = float(np.clip(node.z_ff+node.z_p*error-node.z_d*node.pressure_velocity+
                              node.z_i*node.z_integral,-node.z_max,node.z_max))
            node.send(1.35*speed*f,1.15*speed*r,z,.16*speed*yaw)
            if axes!=last_action:
                node.report('manual_axes',axes=axes)
                last_action = axes
            if now-last_write>.12:
                last_write=now
                sample=node.admitted()
                if sample is not None:
                    last_pose=[float(x) for x in sample[0]]
                data=dict(time=now,axes=axes,depth=depth,blocked=blocked or inhibited,
                          tracking=sample is not None,pose=last_pose,
                          elapsed=(node.tick-node.started)*1e-9)
                (BUS/'temp').write_text(json.dumps(data))
                (BUS/'temp').replace(BUS/'state')
        node.timer.callback = direct


def camera():
    import rclpy
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    import cv2
    rclpy.init()
    node = rclpy.create_node('b0_manual_view')
    bridge = CvBridge()
    last = 0
    def frame(msg):
        nonlocal last
        if time.monotonic()-last<.14:
            return
        last = time.monotonic()
        pixels = bridge.imgmsg_to_cv2(msg,'bgr8')
        (BUS/'next.jpg').write_bytes(cv2.imencode('.jpg',pixels,[cv2.IMWRITE_JPEG_QUALITY,82])[1].tobytes())
        (BUS/'next.jpg').replace(BUS/'frame.jpg')
    node.create_subscription(Image,'/bluerov2/stereo/left/image_color',frame,qos_profile_sensor_data)
    rclpy.spin(node)


if __name__=='__main__':
    camera()
