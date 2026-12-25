"""Export genuine left-camera RGB8 frames from a sealed rosbag2 SQLite run."""

import argparse
from contextlib import ExitStack, closing
import json
from math import isfinite
import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import tempfile

import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[1] / 'experiments' / 'audits'))
from audit_hold_stereo_profile import CDR, NS, source_stamp


TOPIC = '/bluerov2/stereo/left/image_color'
SCOPE = ('Recorded left sensor view, not spectator view. Frames ordered by ROS source stamp. '
         'Constant-rate visual preview, not a timing replay; source gaps are not preserved.')


def load_rgb8(data):
    message = CDR(data)
    if not message.string():
        raise ValueError('left image has no frame_id')
    height, width = message.read('I', 4, 2)
    encoding = message.string()
    message.read('B', 1)  # is_bigendian does not affect RGB8 byte channels.
    step, size = message.read('I', 4, 2)
    if (not width or not height or width % 2 or height % 2 or encoding != 'rgb8' or step != width * 3
            or size != height * step or not 0 <= len(data) - message.offset - size <= 3):
        raise ValueError('expected even-sized, tightly packed RGB8 left camera data')
    pixels = memoryview(data)[message.offset:message.offset + size]
    return message.stamp, width, height, pixels


def export(run, out, seconds, start_seconds, fps):
    raw = run / 'raw'
    if not (raw / 'metadata.yaml').is_file() or not list(raw.glob('*.db3')):
        raise ValueError(f'expected a sealed SQLite bag at {raw}')
    if out.exists() or out.is_symlink():
        raise FileExistsError(out)
    with ExitStack() as stack:
        files = [stack.enter_context(closing(sqlite3.connect(f'{db.resolve().as_uri()}?mode=ro', uri=True)))
                 for db in sorted(raw.glob('*.db3'))]
        records = []
        for disk, db in enumerate(files):
            for topic_id, message_type, wire_format in db.execute(
                    'SELECT id,type,serialization_format FROM topics WHERE name=?', (TOPIC,)):
                if (message_type, wire_format) != ('sensor_msgs/msg/Image', 'cdr'):
                    raise ValueError(f'unexpected type or serialization on {TOPIC}')
                for row_id, prefix in db.execute('SELECT id,substr(data,1,12) FROM messages WHERE topic_id=?',
                                                (topic_id,)):
                    stamp = source_stamp(prefix)
                    if not stamp:
                        raise ValueError('invalid source stamp on left camera frame')
                    records.append((stamp, disk, row_id))
        if not records:
            raise ValueError(f'no left camera frames on {TOPIC}')
        records.sort()
        first = records[0][0] + int(start_seconds * NS)
        end = first + int(seconds * NS)
        selected = [row for row in records if first <= row[0] < end]
        if not selected:
            raise ValueError('no left frames in the requested source interval')

        def frame(record):
            stamp, disk, row_id = record
            data, = files[disk].execute('SELECT data FROM messages WHERE id=?', (row_id,)).fetchone()
            source, width, height, rgb = load_rgb8(data)
            if source != stamp:
                raise ValueError('left source stamp changed since indexing')
            return width, height, rgb

        width, height, _ = frame(selected[0])
        with tempfile.TemporaryDirectory(prefix='.hold_camera_', dir=out.parent) as temp:
            video = Path(temp) / 'clip.mp4'
            command = ['ffmpeg', '-v', 'error', '-nostdin', '-n', '-f', 'rawvideo',
                       '-pix_fmt', 'rgb24', '-video_size', f'{width}x{height}', '-framerate', str(fps),
                       '-i', 'pipe:0', '-an', '-c:v', 'libx264', '-preset', 'fast', '-pix_fmt', 'yuv420p',
                       '-threads', '2', '-metadata', 'title=Stonefish recorded left camera',
                       '-metadata', f'comment={SCOPE}', '-movflags', '+faststart', str(video)]
            with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
                try:
                    last = 0
                    for record in selected:
                        w, h, rgb = frame(record)
                        if (w, h) != (width, height) or record[0] <= last:
                            raise ValueError('inconsistent raster or duplicate source stamp in clip')
                        process.stdin.write(rgb)
                        last = record[0]
                    process.stdin.close()
                    if process.wait() != 0:
                        raise RuntimeError('ffmpeg failed to encode the left camera clip')
                except BaseException:
                    process.kill()
                    raise
            os.link(video, out)  # Publish only complete MP4. Never replace an existing path.
    return dict(file=str(out), topic=TOPIC, width=width, height=height, frames=len(selected),
                first_source_ns=selected[0][0], last_source_ns=selected[-1][0], cfr_fps=fps, scope=SCOPE)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    cli.add_argument('--out', required=True, type=Path, help='new MP4 path')
    cli.add_argument('--seconds', type=float, default=10., help='source-clock interval length (default: 10)')
    cli.add_argument('--start-seconds', type=float, default=0., help='source-clock offset from first frame')
    cli.add_argument('--fps', type=int, default=10, help='constant-rate preview playback (default: 10)')
    args = cli.parse_args()
    if (args.out.suffix.lower() != '.mp4' or not 0 < args.fps <= 120
            or not isfinite(args.seconds) or args.seconds <= 0
            or not isfinite(args.start_seconds) or args.start_seconds < 0):
        cli.error('expected MP4 output, positive seconds and FPS, and a nonnegative offset')
    try:
        print(json.dumps(export(args.run, args.out, args.seconds, args.start_seconds, args.fps), indent=2))
    except (OSError, RuntimeError, ValueError, sqlite3.Error, struct.error) as exc:
        cli.exit(2, f'{cli.prog}: {exc}\n')


if __name__ == '__main__':
    main()
