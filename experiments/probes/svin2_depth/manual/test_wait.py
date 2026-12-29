"""Exercise the isolated pre-camera collector without starting a simulator."""
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import patch
import os
import runpy
import sys


def exercise(script, imu_topic='/bluerov2/imu', mode='supported_stationary', skip=False, rows=211):
    callbacks, packet = {}, []

    def event_loop(node, timeout_sec):
        for i in range(rows):
            if '/bluerov2/imu' in callbacks:
                callbacks['/bluerov2/imu'](sample(i))
        callbacks['/bluerov2/stereo/left/image_color'](sample(200))

    def sample(i):
        stamp = Obj(sec=1 + i // 200, nanosec=(i % 200) * 5000000)
        return Obj(header=Obj(stamp=stamp), angular_velocity=Obj(x=.0001, y=-.0002, z=.0003),
                   linear_acceleration=Obj(x=0., y=0., z=-9.81))

    def subscribe(cls, topic, callback, qos):
        callbacks[topic] = callback

    def execute(command, args):
        if command != 'okvis_node' or args != ['okvis_node', 'imu:=' + imu_topic]:
            raise RuntimeError('Existing command line changed')
        packet.append(os.environ.get('SVIN2_PRECAMERA_IMU'))

    node = Obj(create_subscription=subscribe, destroy_node=lambda: None)
    ros = Obj(init=lambda: None, shutdown=lambda: None, create_node=lambda name: node, spin_once=event_loop)
    modules = {'rclpy': ros, 'rclpy.qos': Obj(qos_profile_sensor_data=object()),
               'sensor_msgs': Obj(), 'sensor_msgs.msg': Obj(Image=object, Imu=object)}
    env = {'STAGE2_VIO_STARTUP_MODE': mode, 'B0_DISABLE_WAIT_CAMERA': str(int(skip)),
           'SVIN2_PRECAMERA_IMU': 'stale'}

    def replace_process(cmd, args):
        execute(cmd, args)
        raise SystemExit(0)

    with patch.dict(sys.modules, modules), patch.dict(os.environ, env, clear=True), \
         patch.object(sys, 'argv', [str(script),'--','okvis_node','imu:=' + imu_topic]), \
         patch.object(os, 'execvp', replace_process):
        try:
            runpy.run_path(str(script))
        except SystemExit as e:
            if e.code != 0:
                raise
    assert len(packet) == 1
    return packet[0]


if __name__ == '__main__':
    target = Path(sys.argv[1])
    values = exercise(target).split()
    assert values[:2] == ['2000000000', '201'] and len(values) == 2 + 201 * 7
    assert int(values[2]) == 1000000000 and int(values[-7]) == 2000000000
    assert list(map(float, values[3:9])) == [.0001, -.0002, .0003, 0., 0., -9.81]
    for keywords in [{'skip': True}, {'mode': 'legacy_replay'}, {'imu_topic': 'other'}, {'rows': 0}]:
        assert exercise(target, **keywords) is None
    print('First image, timestamps, channel order, command, fallback and stale packet checks passed')
