"""Query live B0 bay maps in the final task window without publishing anything."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from nav_msgs.msg import Odometry
from octomap_msgs.msg import Octomap
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from export_b0_octomap_3d import check_native_file, map_stamp
from local_mapping_odom import admitted_stamp, source_ns
from project_guarded_native_b0 import RUNTIME, compile_decoder
from run_native_3d_plan import CLEARANCE_M, CertifiedSpace, FLIP, load_leaves, query


MAP = '/stage3/map/octomap_full'
PRIVATE_TF = '/stage3/live_tf'
STATUS = '/stage2/feedback/status'
ODOM = '/stage3/provisional/odometry'
ENDPOINTS = ((.85, -.15, 3.25), (2.40, 1.10, 3.25))
PERIOD_NS = 1_000_000_000
BRACKET_NS = 100_000_000
TASK_LEAD_NS = 8_000_000_000
TAIL_NS = 2_000_000_000
DEMO_TAIL_NS = 4_000_000_000


def stable_alignment(transforms, stamp):
    low = max((t for t in transforms if stamp-BRACKET_NS<=t<=stamp),default=None)
    high = min((t for t in transforms if stamp<=t<=stamp+BRACKET_NS),default=None)
    if low is None or high is None:
        return None
    r,t = transforms[low]
    other_r,other_t = transforms[high]
    if ((r.inv()*other_r).magnitude()<=1e-8
            and np.allclose(t,other_t,atol=1e-8,rtol=0)):
        return r,t,(low,high)
    return None


def decode_and_query(decoder, message, alignment, task):
    stamp,receipt,start,finish = task
    r,t,bracket = alignment
    data = message.data.tobytes()
    with TemporaryDirectory(prefix='b0-live-3d-query-') as path:
        files = [Path(path)/name for name in ('payload.bin','native.ot','leaves.csv')]
        files[0].write_bytes(data)
        subprocess.run([str(decoder),str(message.resolution),*map(str,files)],
                       check=True,capture_output=True,timeout=2.5)
        check_native_file(files[1],data)
        volume=load_leaves(files[2],message.resolution,message.header.frame_id)
    cert=CertifiedSpace(volume,CLEARANCE_M)
    a,b=(FLIP*(r.apply(FLIP*np.asarray(p))+t) for p in ENDPOINTS)
    three=query(volume,a,b,cert=cert)
    if not (cert.contains(a) and cert.contains(b)):
        fixed=dict(result='STOP',start_certified=cert.contains(a),goal_certified=cert.contains(b))
    elif volume.index(a)[2]!=volume.index(b)[2]:
        fixed=dict(result='not_comparable_native_layer',start_certified=True,goal_certified=True)
    else:
        z=(a[2]+b[2])*.5
        fixed=query(volume,[a[0],a[1],z],[b[0],b[1],z],fixed=True,cert=cert)
    local=[(FLIP*r.inv().apply(FLIP*np.asarray(p)-t)).tolist() for p in three['path_ned_m']]
    return dict(kind='live_map_query',source_stamp_ns=stamp,query_dispatched_source_ns=receipt,
                task_started_source_ns=start,task_finished_source_ns_when_dispatched=finish,
                source_pose_admission_exact=True,map_from_odom_bracket_ns=bracket,
                clearance_m=CLEARANCE_M,native_resolution_m=volume.step,frozen_local_ned_endpoints=ENDPOINTS,
                native_payload_sha256=hashlib.sha256(data).hexdigest(),
                truth_in_map=False,published_commands=False,
                fixed_depth=fixed,three_d=three,path_local_ned_m=local)


def latest_task(path):
    if not path.is_file():
        return None,None
    start,finish=None,None
    for line in path.read_text().splitlines():
        try:
            event=json.loads(line)
        except json.JSONDecodeError:  # pilot may be appending this last row
            continue
        if event.get('event')=='task_started':
            start=event['source_ns']
        if event.get('event')=='task_finished':
            finish=event['source_ns']
    return start,finish


class Observer(Node):
    def __init__(self, args, decoder, output):
        super().__init__('stage3_live_bay_3d_probe')
        self.pilot=args.pilot
        self.task_ns=round(args.task_seconds*1e9)
        self.tail_ns=DEMO_TAIL_NS if args.observe_demo_tail else TAIL_NS
        self.decoder,self.output=decoder,output
        self.maps=deque(maxlen=12)
        self.transform={}
        self.admitted=deque(maxlen=480)
        self.poses=deque(maxlen=480)
        self.running=None
        self.last_job=0
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.create_subscription(Octomap,MAP,self.on_map,qos_profile_sensor_data)
        self.create_subscription(TFMessage,PRIVATE_TF,self.on_tf,100)
        self.create_subscription(String,STATUS,self.on_status,qos_profile_sensor_data)
        self.create_subscription(Odometry,ODOM,self.on_pose,qos_profile_sensor_data)
        self.create_timer(.10,self.schedule)

    def persist(self, row):
        self.output.write(json.dumps(row,allow_nan=False)+'\n')
        self.output.flush()

    def on_map(self, message):
        # Startup can legitimately publish a structurally empty native map.
        if len(message.data):
            self.maps.append((map_stamp(message),message))

    def on_tf(self, message):
        for item in message.transforms:
            if (item.header.frame_id,item.child_frame_id)!=('stage3_map','stage3_odom'):
                continue
            s=source_ns(item.header.stamp)
            q=item.transform.rotation
            p=item.transform.translation
            rotation=Rotation.from_quat([q.x,q.y,q.z,q.w])
            self.transform[s]=(rotation,np.array([p.x,p.y,p.z]))
        if len(self.transform)>400:
            cutoff=sorted(self.transform)[-300]
            self.transform={s:v for s,v in self.transform.items() if s>=cutoff}

    def on_status(self, msg):
        if (s:=admitted_stamp(json.loads(msg.data))) is not None:
            self.admitted.append(s)

    def on_pose(self, msg):
        if (msg.header.frame_id,msg.child_frame_id)==('stage3_odom','stage3_base_link'):
            self.poses.append(source_ns(msg.header.stamp))

    def result(self, wait=False):
        if self.running is None or (not wait and not self.running.done()):
            return
        try:
            self.persist(self.running.result())
        except (ValueError,OSError,RuntimeError,subprocess.SubprocessError) as error:
            self.persist(dict(kind='live_map_query_failed',source_stamp_ns=self.last_job,error=str(error)))
        finally:
            self.running=None

    def schedule(self):
        self.result()
        if self.running is not None:
            return
        start,finish=latest_task(self.pilot)
        if start is None:
            return
        now=self.get_clock().now().nanoseconds
        if finish is not None and now>finish+self.tail_ns:
            return
        eligibility=start+max(0,self.task_ns-TASK_LEAD_NS)
        for stamp,msg in sorted(self.maps,key=lambda ref:ref[0],reverse=True):
            if not (stamp>=eligibility and stamp>=self.last_job+PERIOD_NS
                    and stamp<=now and stamp in self.admitted and stamp in self.poses
                    and (finish is None or stamp<=finish+self.tail_ns)):
                continue
            alignment=stable_alignment(self.transform,stamp)
            if alignment is None:
                continue
            self.last_job=stamp
            self.running=self.pool.submit(decode_and_query,self.decoder,msg,alignment,(stamp,now,start,finish))
            break

    def close(self):
        self.result(wait=True)
        self.pool.shutdown(wait=True,cancel_futures=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pilot',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--task-seconds',type=float,required=True)
    parser.add_argument('--observe-demo-tail', action='store_true',
                        help='query through 4 s of the existing 5.25 s passive capture tail')
    args,ros_args=parser.parse_known_args()
    if not math.isfinite(args.task_seconds) or args.task_seconds<=8.:
        parser.error('nominal task must exceed 8 seconds')
    with args.output.open('x') as output, TemporaryDirectory(prefix='b0-live-3d-decoder-') as loc:
        with args.output.with_suffix('.build.log').open('x') as log:
            decoder=compile_decoder(Path(loc),RUNTIME,log)
        rclpy.init(args=ros_args)
        node=Observer(args,decoder,output)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt,ExternalShutdownException):
            pass
        finally:
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    main()
