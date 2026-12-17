"""Export the final accumulated optical/acoustic cloud from a live_opti raw bag."""

import argparse
import json
import sqlite3
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


def export(bag_db, out, topics):
    con = sqlite3.connect(bag_db)
    summary = {}
    for topic, name in topics:
        row = con.execute(
            'select timestamp, data from messages join topics on messages.topic_id=topics.id '
            'where topics.name=? order by timestamp desc limit 1', (topic,)).fetchone()
        if row is None:
            raise ValueError(f'missing topic {topic}')
        msg = deserialize_message(row[1], PointCloud2)
        n = msg.width * msg.height
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
        xyz = raw[:, :12].copy().view('<f4').reshape(n, 3)
        rgb = raw[:, 12:16].copy().view('<u4').reshape(n)
        source = raw[:, 16:20].copy().view('<i4').reshape(n) if msg.point_step >= 20 else np.zeros(n, np.int32)
        good = np.isfinite(xyz).all(axis=1)
        xyz, rgb, source = xyz[good], rgb[good], source[good]
        np.savez_compressed(out / f'{name}.npz', xyz=xyz, rgb=rgb, source=source,
                            frame=msg.header.frame_id,
                            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        summary[name] = dict(topic=topic, frame=msg.header.frame_id, points=int(good.sum()),
                             min=xyz.min(0).tolist(), max=xyz.max(0).tolist(),
                             sources={int(k): int(v) for k, v in zip(*np.unique(source, return_counts=True))})
    (out / 'final_maps.json').write_text(json.dumps(summary, indent=2) + '\n')
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag_db', type=Path)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    topics = (('/stage3/opti_acoustic/cloud_map', 'final_fused_map'),
              ('/stage3/opti_acoustic/acoustic_map', 'final_acoustic_map'))
    print(json.dumps(export(args.bag_db, args.output, topics), indent=2))


if __name__ == '__main__':
    main()
