#!/usr/bin/env python3
"""Wait for the first camera frame, then exec the real estimator process.

Stonefish warms up its rendering pipeline for a few seconds after the
simulation clock starts. Starting the estimator immediately makes its
short stationary-startup window expire before the first usable frame
arrives. Waiting for the first delivered image keeps the estimator's own
startup logic unchanged.
"""
import os
import sys
import time

DEFAULT_TOPIC = '/bluerov2/stereo/left/image_color'
args = sys.argv[1:]
topic = DEFAULT_TOPIC
timeout_s = 20.0
if '--' in args:
    sep = args.index('--')
    opts, command = args[:sep], args[sep + 1:]
else:
    opts, command = args, []
i = 0
while i < len(opts):
    if opts[i] == '--topic' and i + 1 < len(opts):
        topic = opts[i + 1]; i += 2
    elif opts[i] == '--timeout' and i + 1 < len(opts):
        timeout_s = float(opts[i + 1]); i += 2
    else:
        i += 1
if not command:
    print('wait_camera_exec: missing command after --', file=sys.stderr)
    raise SystemExit(2)
if os.environ.get('B0_DISABLE_WAIT_CAMERA') == '1':
    os.execvp(command[0], command)

start = time.monotonic()
try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node(f'b0_wait_camera_{os.getpid()}')
    got = []
    node.create_subscription(Image, topic, lambda msg: got.append(1), qos_profile_sensor_data)
    deadline = start + timeout_s
    while not got and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass
    waited = time.monotonic() - start
    if got:
        print(f'[B0_WAIT_CAMERA] first_frame topic={topic} wait_ms={waited*1000:.1f}', file=sys.stderr)
    else:
        print(f'[B0_WAIT_CAMERA] timeout topic={topic} wait_ms={waited*1000:.1f}', file=sys.stderr)
except Exception as exc:
    print(f'[B0_WAIT_CAMERA] disabled reason={exc!r}', file=sys.stderr)
os.execvp(command[0], command)
