# wait_camera.py — wrap an estimator argv so it starts after the first camera frame.
from pathlib import Path
import os
import sys

DEFAULT_TOPIC = '/bluerov2/stereo/left/image_color'


def wrap(argv, root, *, helper=None):
    if os.environ.get('B0_DISABLE_WAIT_CAMERA') == '1':
        return argv
    values = [str(x) for x in argv]
    topic = next((x.split(':=', 1)[1] for x in values if x.startswith('camera0:=')), DEFAULT_TOPIC)
    helper = helper or Path(root) / 'scripts/handoff/wait_camera_exec.py'
    return [sys.executable, str(helper), '--topic', topic, '--', *values]
