"""Write and verify a source-time ROS 2 bag of guarded native OctoMap snapshots."""

from array import array
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import sysconfig

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/export'))
from export_b0_octomap_3d import RUNTIME, check_native_file
from local_mapping_odom import ODOM


TOPIC = '/stage3/shadow/guarded_octomap_full'
INTERVAL_NS = 500_000_000


def explicit_rows(grid):
    """Unknown keys never reach the octree; no raycasting takes place here."""
    free = grid.free & ~grid.guard & ~grid.occupied
    observed = np.flatnonzero(grid.occupied | free)
    xyz = grid.xyz(observed)
    return np.c_[xyz, grid.occupied[observed]]


def compile_writer(out, runtime=RUNTIME):
    source = Path(__file__).with_name('write_guarded_octomap.cpp')
    libs = runtime/'usr/lib'/sysconfig.get_config_var('MULTIARCH')
    binary = out/'native_writer'
    command = ['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',
               '-I',str(runtime/'usr/include'),str(source),'-L',str(libs),
               f'-Wl,-rpath,{libs}','-loctomap','-loctomath','-o',str(binary)]
    with (out/'build.log').open('x') as log:
        log.write(json.dumps(command)+'\n')
        log.flush()
        subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True)
    return binary


class NativeSeries:
    def __init__(self, out):
        import rosbag2_py
        self.out = out
        out.mkdir()
        self.binary = compile_writer(out)
        self.track = []
        self.last = None
        self.storage = rosbag2_py.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3')
        self.cdr = rosbag2_py.ConverterOptions('cdr','cdr')
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(self.storage,self.cdr)
        self.writer.create_topic(rosbag2_py.TopicMetadata(name=TOPIC,type='octomap_msgs/msg/Octomap',
                                                          serialization_format='cdr'))

    def capture(self, tick, grid, *, last=False):
        from octomap_msgs.msg import Octomap
        from rclpy.serialization import serialize_message
        if self.track and tick-self.track[-1]['tick_ns'] < INTERVAL_NS and not last:
            return
        rows = explicit_rows(grid)
        digest = sha256(rows.tobytes()).hexdigest()
        if not len(rows) or self.last==digest:
            return
        path = self.out/'latest.ot'
        # Write a new candidate and only replace the previously verified snapshot
        # after the native reader checked every leaf key and state.
        candidate = self.out/'candidate.ot'
        content = ''.join(f'{x:.10f} {y:.10f} {z:.10f} {int(o)}\n' for x,y,z,o in rows)
        with (self.out/'native_writer.log').open('a') as log:
            result = subprocess.run([self.binary,str(grid.step),candidate],text=True,input=content,
                                    stdout=subprocess.PIPE,stderr=log,check=True)
        counts = json.loads(result.stdout)
        n_occupied = int(rows[:,3].sum())
        if (counts['observed_occupied_leaves']!=n_occupied
                or counts['observed_free_leaves']!=len(rows)-n_occupied):
            raise ValueError('native leaf counts do not match the guarded state')
        payload = candidate.read_bytes().partition(b'\ndata\n')[2]
        if not payload:
            raise ValueError('empty native full tree payload')
        check_native_file(candidate,payload)
        msg = Octomap()
        msg.header.stamp.sec,msg.header.stamp.nanosec = divmod(int(tick),1_000_000_000)
        msg.header.frame_id = ODOM
        msg.binary,msg.id,msg.resolution = False,'ColorOcTree',grid.step
        msg.data = array('b')
        msg.data.frombytes(payload)
        self.writer.write(TOPIC,serialize_message(msg),int(tick))
        candidate.replace(path)
        self.last = digest
        self.track.append(dict(tick_ns=int(tick),sha256=sha256(payload).hexdigest(),
                               resolution_m=grid.step,**counts))

    def finish(self):
        from octomap_msgs.msg import Octomap
        from rclpy.serialization import deserialize_message
        from rosbag2_py import SequentialReader
        self.writer = None  # close SQLite and flush metadata before readback
        if not self.track:
            raise ValueError('no guarded native map was produced')
        reader = SequentialReader()
        reader.open(self.storage,self.cdr)
        schema = [(item.name,item.type) for item in reader.get_all_topics_and_types()]
        if schema!=[(TOPIC,'octomap_msgs/msg/Octomap')]:
            raise ValueError('unexpected output topic or type')
        for item in self.track:
            if not reader.has_next():
                raise ValueError('missing guarded native map message')
            topic,cdr,tick = reader.read_next()
            msg = deserialize_message(cdr,Octomap)
            header = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if (topic!=TOPIC or tick!=item['tick_ns'] or header!=tick or msg.header.frame_id!=ODOM
                    or msg.binary or msg.id!='ColorOcTree' or msg.resolution!=item['resolution_m']
                    or sha256(msg.data.tobytes()).hexdigest()!=item['sha256']):
                raise ValueError('ROS 2 readback changed native tree, frame, or source stamp')
        if reader.has_next():
            raise ValueError('unexpected extra native map message')
        del reader
        self.binary.unlink()
        summary = dict(topic=TOPIC,frame=ODOM,truth='not used',messages=len(self.track),
                       rosbag_readback_exact=True,period_floor_s=INTERVAL_NS/1e9,
                       scope='isolated offline source-time output; not a live-rate test or a planner feed',
                       snapshots=self.track)
        (self.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        return summary
