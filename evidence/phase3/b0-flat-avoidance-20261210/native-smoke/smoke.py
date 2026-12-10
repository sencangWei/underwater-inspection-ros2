import json, os, pathlib, subprocess, sys, threading, time
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_msgs.msg import TFMessage
from flat_nav2 import FlatNav2, planner_config, planner_jobs
from volume_planner import Volume
rclpy.init()
out=pathlib.Path(sys.argv[1])
cfg=out/'nav2.yaml'; cfg.write_text(yaml.safe_dump(planner_config()))
jobs=[]
for name, cmd in planner_jobs(cfg).items():
    with open(out/(name+'.log'),'w') as log:
        jobs.append(subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT))
source=rclpy.create_node('flat_nav2_test_input')
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
tf=source.create_publisher(TFMessage,'/stage3/live_tf_static',qos)
clock=source.create_publisher(Clock,'/clock',10)
def transform(a,b):
    msg=TransformStamped()
    msg.header.frame_id=a
    msg.child_frame_id=b
    msg.transform.rotation.w=1.
    return msg
transforms=[transform('stage3_map','stage3_odom'),transform('stage3_odom','stage3_base_link')]
tf.publish(TFMessage(transforms=transforms))
running=threading.Event()
start_wall_ns=time.monotonic_ns()
tick=lambda: start_wall_ns+int(.6*(time.monotonic_ns()-start_wall_ns))
def tick_loop():
    while not running.wait(.01):
        ns=tick()
        msg=Clock()
        msg.clock.sec,msg.clock.nanosec=divmod(ns,10**9)
        clock.publish(msg)
t=threading.Thread(target=tick_loop)
t.start()
planner=FlatNav2()
try:
    vals=np.zeros((65,48,10),np.int8)
    vals[34:39,22:26,:]=1
    volume=Volume(vals,[-1.,-2.4,2.],.1,'local_ned')
    rows=[]
    raw=[]
    for i in range(20):
        wall=time.monotonic()
        raw=planner.plan(volume,tick(),(.65,0.,2.5),(4.,0.,2.5),half_height_m=.24)
        rows.append((planner.last_status,round(time.monotonic()-wall,4),len(raw)))
        if raw: break
        time.sleep(.15)
    print(json.dumps({'tries':rows,'path_points':len(raw),'path_max_abs_lateral_m':max((abs(e) for n,e,d in raw),default=None)}),flush=True)
    assert raw and all(d==2.5 for n,e,d in raw)
    assert max(abs(e) for n,e,d in raw)>.4
    wall_block=vals.copy(); wall_block[34:39,:,:]=-1
    blocked=Volume(wall_block,[-1.,-2.4,2.],.1,'local_ned')
    wall=time.monotonic()
    assert not planner.plan(blocked,tick(),(.65,0.,2.5),(4.,0.,2.5),half_height_m=.24)
    print(json.dumps({'unknown_wall_status':planner.last_status,'duration_s':round(time.monotonic()-wall,4)}),flush=True)
    assert planner.last_status=='nav2_no_route'
finally:
    planner.close()
    running.set()
    t.join()
    source.destroy_node()
    rclpy.try_shutdown()
    for p in reversed(jobs):
        p.terminate()
    for p in jobs:
        try: p.wait(timeout=2.)
        except subprocess.TimeoutExpired: p.kill()
