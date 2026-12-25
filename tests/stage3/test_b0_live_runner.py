from pathlib import Path
import sys
import time

import rclpy
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from b0_live_runner_observer import LiveCapture
from run_b0_live_rtabmap import DERIVED, LIVE_TF, LIVE_TF_STATIC, mapping_jobs, runtime_environment


def test_mapping_jobs_use_isolated_tf_and_admitted_source(tmp_path):
    jobs = mapping_jobs(tmp_path,tmp_path/'config_snapshot')
    assert set(jobs) == {'stage3_observer', 'stage3_inputs', 'rtabmap'}
    for argv in jobs.values():
        assert f'/tf:={LIVE_TF}' in argv and f'/tf_static:={LIVE_TF_STATIC}' in argv
        assert not any('/bluerov2/odometry' in arg or '/bluerov2/setpoint/pwm' in arg for arg in argv)
    assert '--provisional-odom' in jobs['stage3_inputs']
    assert 'odom:=/stage3/provisional/odometry' in jobs['rtabmap']
    assert {'subscribe_stereo:=true', 'subscribe_odom:=true', 'approx_sync:=false',
            'use_sim_time:=true'} <= set(jobs['rtabmap'])


def test_derived_bag_topics_include_map_and_sync_evidence_not_duplicate_images():
    assert {'/stage3/map/info','/stage3/map/octomap_grid','/stage3/provisional/odometry',LIVE_TF,LIVE_TF_STATIC,
            '/stage3/stereo/left/camera_info','/stage3/stereo/right/camera_info'} <= set(DERIVED)
    assert not any(x.endswith(('/image_rect','/cloud_map')) for x in DERIVED)


def test_runtime_environment_preserves_original_ros_paths(monkeypatch,tmp_path):
    for key in ('AMENT_PREFIX_PATH','LD_LIBRARY_PATH','PYTHONPATH'):
        monkeypatch.setenv(key,'/existing/project-prefix')
    env=runtime_environment(tmp_path)
    assert all(x.endswith(':/existing/project-prefix') for x in env.values())
    assert env['AMENT_PREFIX_PATH'].split(':')[0]==str(tmp_path/'opt/ros/humble')


def test_graph_audit_labels_public_and_remapped_tf_independently(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    monkeypatch.setenv('ROS_DOMAIN_ID','221')
    rclpy.init(args=['--ros-args','-r',f'/tf:={LIVE_TF}'])
    public=rclpy.create_node('test_tf_public',use_global_arguments=False)
    private=rclpy.create_node('test_tf_private')
    observer=LiveCapture()
    try:
        public.create_publisher(TFMessage,'/tf',10)
        private.create_publisher(TFMessage,'/tf',10)
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            observer.audit_endpoints()
            if observer.graph['/tf']['publishers'] and observer.graph[LIVE_TF]['publishers']:
                break
            rclpy.spin_once(observer,timeout_sec=.05)
        assert {x[1] for x in observer.graph['/tf']['publishers']}=={'test_tf_public'}
        assert {x[1] for x in observer.graph[LIVE_TF]['publishers']}=={'test_tf_private'}
    finally:
        observer.graph_probe.destroy_node()
        observer.destroy_node()
        private.destroy_node()
        public.destroy_node()
        rclpy.try_shutdown()


def test_mapping_jobs_can_route_rtab_tf_to_unified_topic(tmp_path):
    jobs = mapping_jobs(tmp_path, tmp_path/'config_snapshot', rtab_tf_topic='/stage3/rtab_tf')
    assert '/tf:=/stage3/rtab_tf' in jobs['rtabmap']
    assert '/tf:=/stage3/live_tf' in jobs['stage3_inputs']
    assert '/tf:=/stage3/live_tf' in jobs['stage3_observer']
