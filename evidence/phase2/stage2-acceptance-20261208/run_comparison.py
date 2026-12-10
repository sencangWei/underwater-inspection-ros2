"""Phase 2-5 B0/T2 same-task comparison in an isolated live Stonefish 1.6 domain."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
CLOCK=ROOT/'.local/stage2-sample-clock'
NATIVE=ROOT/'.local/stage2-svin2-acceptance/install/lib/okvis_ros/okvis_node'
sys.path.insert(0,str(ROOT/'stage1/tools'))
from run_case import load_case,render_case

TOPICS=[
    '/clock','/bluerov2/imu','/bluerov2/pressure','/bluerov2/msis/last_beam',
    '/bluerov2/stereo/left/image_color','/bluerov2/stereo/right/image_color',
    '/bluerov2/stereo/left/camera_info','/bluerov2/stereo/right/camera_info',
    '/tf','/tf_static','/bluerov2/odometry','/stage2_vio/okvis_odometry',
    '/stage2_vio/stage2_state_quality','/stage2/feedback/odometry','/stage2/feedback/depth',
    '/stage2/feedback/status','/stage2/feedback/svin2_pressure','/stage2/pilot/event','/stage2/pilot/reference',
    '/bluerov2/thruster_manager/input_stamped','/bluerov2/setpoint/pwm',
    '/bluerov2/thrusters_state','/stage1_sim/current_velocity_applied',
]


def install_support(world):
    doc=ET.parse(world)
    node=doc.getroot()
    node.append(ET.fromstring('''<robot name="fixture_anchor" fixed="true" self_collisions="false">
      <base_link name="base_link" type="box" physics="submerged">
        <dimensions xyz="0.1 0.1 0.1"/><origin xyz="0 0 0" rpy="0 0 0"/>
        <material name="Concrete"/><look name="gray"/>
      </base_link><world_transform xyz="-8 0 3" rpy="0 0 0"/>
    </robot>'''))
    node.append(ET.fromstring('''<glue name="stage2_comparison_support" activated="true">
      <first_body name="bluerov2/base_link"/><second_body name="fixture_anchor/base_link"/>
      <ros_service topic="/stage2_comparison/support"/>
    </glue>'''))
    doc.write(world,encoding='utf-8',xml_declaration=True)


def config_snapshot(out,args):
    cfg=load_case(args.case,(-5.15,0.,2.5),False)
    cfg.update(camera_profile='480p',camera_readback='rgba',msis_preview='off',msis_readback='async',
               stereo_async_readback=True,msis_stereo_coschedule=True,spectator_hz=None,
               feedback_source=args.feedback_source)
    directory=out/'config_snapshot'
    scene=render_case(cfg,directory)
    install_support(scene)
    robot=directory/'robot.scn'
    doc=ET.parse(robot)
    if args.headless_truth:
        for parent in doc.getroot().iter():
            for child in parent.findall('sensor'):
                if child.get('name') in ('camera_left','camera_right','msis'):
                    parent.remove(child)
    else:
        sonar_sensor=doc.find('.//sensor[@name="msis"]')
        sonar=sonar_sensor.find('settings')
        lo,hi=args.msis_sector_bins
        sonar.set('rotation_min',f'{lo*.9:.1f}'); sonar.set('rotation_max',f'{hi*.9:.1f}')
        if args.msis_beam_rate_hz is not None:
            sonar_sensor.set('rate',str(args.msis_beam_rate_hz))
    if args.imu_noise_vectors:
        # Stonefish 1.6 ParseVector requires three components. Preserve each
        # intended scalar as its original independent per-axis standard deviation.
        noise=doc.find('.//sensor[@name="imu"]/noise')
        for field in ('angle','angular_velocity','linear_acceleration'):
            parts=noise.attrib[field].split()
            if len(parts)!=1:
                raise ValueError(f'{field}: unexpected inherited noise schema')
            noise.set(field,' '.join(parts*3))
    if args.stereo_rate_hz is not None:
        for name in ('camera_left','camera_right'):
            doc.find(f'.//sensor[@name="{name}"]').set('rate',str(args.stereo_rate_hz))
    doc.write(robot,encoding='utf-8',xml_declaration=True)
    assets=ROOT/'install/share/stonefish_description'
    for f in [ROOT/'install/share/stonefish_control/config/bluerov2/hybrid_controller.yaml',
              assets/'data/robots/bluerov2/config/dynamics_params.yaml',ROOT/'stage1/config/fastdds.xml', HERE/'pilot.py']:
        shutil.copy2(f,directory/f.name)
    if args.headless_truth:
        return scene,assets,directory  # No SVIn2 configuration or inputs in this truth-only lane.
    # Live B0 and T2 use the same 480p camera mount and source stamps. Retain
    # both optical sets defined by the original condition files in the scene.
    params=(HERE/'sim-intended-imu-density.yaml' if args.sim_imu_density else
            HERE.parent/'t2-optical-transition-20261208/t2-native-four-sensor.yaml')
    if args.ping360_relative:
        params=HERE/f'sim-intended-imu-density-stream{args.relative_window_frames}.yaml'
    target=directory/'svin2-application.yaml'
    if args.stereo_rate_hz is None and not args.sim_static_bias_diagnostic:
        shutil.copy2(params,target)
    else:
        original=params.read_text()
        if args.stereo_rate_hz is not None:
            if original.count('camera_rate: 10')!=1:
                raise ValueError('camera rate snapshot boundary changed')
            original=original.replace('camera_rate: 10',f'camera_rate: {args.stereo_rate_hz}',1)
        if args.sim_static_bias_diagnostic:
            if original.count('  sigma_bg: 0.03\n')!=1 or original.count('  sigma_ba: 0.1\n')!=1:
                raise ValueError('simulation bias prior snapshot boundary changed')
            original=original.replace('  sigma_bg: 0.03\n','  sigma_bg: 0.0003\n')
            original=original.replace('  sigma_ba: 0.1\n','  sigma_ba: 0.005\n')
        target.write_text(original)
    return scene,assets,directory


def spawn(log,processes,label,argv,extra_env=None):
    log.write(f'START {label} {argv!r}\n')
    env=dict(os.environ,**(extra_env or {}))
    proc=subprocess.Popen(argv,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    processes.append((label,proc))
    return proc


def main(argv=None, *, output_dir=None, pilot_script=None, extra_topics=(), snapshot_extra=None,
         full_qr_native=None, wall_timeout_s=None, headless_truth=False, allow_rendered_t5=False,
         allow_rendered_b1=False, allow_b1_fiducial=False):
    cli=argparse.ArgumentParser(description=__doc__)
    cases=('B0','B1','T5') if headless_truth else (
        'B0','T2',*(('T5',) if allow_rendered_t5 else ()),*(('B1',) if allow_rendered_b1 else ()))
    cli.add_argument('case',choices=cases)
    cli.add_argument('feedback_source',choices=('truth','svin2','fusion') if allow_b1_fiducial else ('truth','svin2'))
    cli.add_argument('sequence',type=int)
    cli.add_argument('--domain',type=int,required=True)
    cli.add_argument('--trace-native',action='store_true')
    cli.add_argument('--square-root',action='store_true',help='compare rank in the reduced Jacobian directly')
    cli.add_argument('--horizontal-marginals',action='store_true',help='admit valid X/Y/heading only, with separate depth')
    cli.add_argument('--resume-bench-task',action='store_true')
    cli.add_argument('--joint-sonar',action='store_true')
    cli.add_argument('--backward-rank',action='store_true',help='detect numerical rank in the projected Jacobian')
    cli.add_argument('--fault-left-camera',action='store_true',help='interrupt one real estimator camera input for a separate fault trial')
    cli.add_argument('--imu-noise-vectors',action='store_true',help='expand legacy scalar IMU XML noise in the 1.6 snapshot')
    cli.add_argument('--sim-imu-density',action='store_true',help='use intended simulation white-noise density, not a real-device calibration')
    cli.add_argument('--preserve-rotation-only-translation',action='store_true')
    cli.add_argument('--native-lm',action='store_true',help='test native Levenberg–Marquardt in place of dogleg')
    cli.add_argument('--bench-pinned-prefix',action='store_true',help='verified fixture prefix only; never a drifting startup assumption')
    cli.add_argument('--ping360-relative',choices=('off','on'),help='matched 36-state independent Ping360 A/B')
    cli.add_argument('--msis-beam-rate-hz',type=int,choices=(34,),help='isolated 20m acoustic flight-time-limited sensor profile')
    cli.add_argument('--strict-visual-temporal',action='store_true',help='native fail-closed temporal consensus gate')
    cli.add_argument('--relative-window-frames',type=int,choices=(20,24,36),default=36)
    cli.add_argument('--covariance-target-qr',action='store_true',help='measure only the required exact projected XY/heading marginals with sparse QR')
    cli.add_argument('--stereo-rate-hz',type=int,choices=(8,),help='slower source cadence experiment; no freshness gate changes')
    cli.add_argument('--sim-static-bias-diagnostic',action='store_true',help='supported simulator bias prior experiment only')
    cli.add_argument('--msis-sector',choices=('right','turn'),default='right',
                     help='T2 turn candidate includes structures ahead and to port')
    cli.add_argument('--imu-conditioned-msis',action='store_true',
                     help='bound gyro sensitivity of XY-only registration in the verified simulation fixture')
    cli.add_argument('--relative-sonar-only',action='store_true',
                     help='one Ping360 measurement path, avoiding correlated native range residuals')
    cli.add_argument('--visual-ransac-budget-gate',action='store_true')
    args=cli.parse_args(argv)
    args.headless_truth=headless_truth
    b1_fiducial = (allow_b1_fiducial and args.case=='B1' and not headless_truth
                   and args.feedback_source=='fusion')
    if allow_b1_fiducial and not b1_fiducial:
        cli.error('surveyed landmark feedback is only for the explicitly aided rendered B1 fixture')
    if args.case in ('T5','B1') and not headless_truth and args.feedback_source!='svin2' and not b1_fiducial:
        cli.error(f'rendered {args.case} requires explicit SVIn2 feedback')
    if headless_truth and args.feedback_source!='truth':
        cli.error('the simulator without camera and sonar accepts only explicit truth feedback')
    args.msis_sector_bins=(0,35) if args.msis_sector=='right' else (-32,16)
    if (args.sequence<=0 or not 1<=args.domain<=232 or args.domain==73 or
        Path(os.environ.get('STAGE1_BRIDGE_BUILD_ROOT','')).resolve()!=CLOCK):
        cli.error('use isolated 1.6 source-clock build, new sequence and DDS domain')
    if full_qr_native is not None and (args.feedback_source!='svin2' or not args.square_root
                                       or args.horizontal_marginals or not full_qr_native.is_file()):
        cli.error('full QR requires an existing native SVIn2 executable and full square-root mode')
    if (args.feedback_source=='svin2' or b1_fiducial) and not NATIVE.is_file():
        cli.error('measured native covariance binary is unavailable')
    if args.horizontal_marginals and args.feedback_source!='svin2':
        cli.error('horizontal marginal mode applies only to native SVIn2')
    if args.sim_static_bias_diagnostic and not (args.imu_noise_vectors and args.sim_imu_density and args.bench_pinned_prefix):
        cli.error('simulated bias experiment requires explicit noise and physical support')
    if args.covariance_target_qr and not args.horizontal_marginals:
        cli.error('target QR is for explicit horizontal-only state')
    if args.backward_rank and not (args.horizontal_marginals or args.square_root):
        cli.error('backward rank experiment requires a square-root marginal mode')
    if args.ping360_relative and (args.case!='T2' or args.feedback_source!='svin2' or not args.sim_imu_density):
        cli.error('relative acoustics here require T2 SVIn2 and the shared simulated IMU configuration')
    if args.msis_sector=='turn' and (args.case!='T2' or args.msis_beam_rate_hz!=34):
        cli.error('turn sector experiment requires T2 and the verified 34 Hz scan setup')
    if args.visual_ransac_budget_gate and not args.strict_visual_temporal:
        cli.error('RANSAC budget requires the strict temporal gate')
    if args.relative_sonar_only and (args.ping360_relative!='on' or args.joint_sonar):
        cli.error('the relative-only path requires live XY and no parallel range factor')
    if args.imu_conditioned_msis and not (args.msis_sector=='turn' and args.ping360_relative and
                                         args.bench_pinned_prefix and args.imu_noise_vectors):
        cli.error('IMU-conditioned MSIS requires the turned sensor profile and verified noisy simulation fixture')
    if args.bench_pinned_prefix and args.feedback_source!='svin2':
        cli.error('bench startup prior only applies to native SVIn2')
    if args.fault_left_camera and args.feedback_source!='svin2':
        cli.error('camera interruption applies to native SVIn2 only')
    suffix='_fault_left' if args.fault_left_camera else ''
    # Older Stage 3 runners replace the default declaration in place.
    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'
    if output_dir is not None:
        out=output_dir
    failed=out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        cli.error('run sequence already exists')
    out.mkdir()
    (out/'roslogs').mkdir()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1',STAGE2_ACCEPTANCE='1',
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT/'stage1/config/fastdds.xml'),
        STAGE1_CAPTURE_ONLY='1',STAGE2_SAMPLE_CLOCK='1',STAGE1_CAMERA_READBACK='rgba',
        STAGE1_STEREO_ASYNC_READBACK='1',STAGE1_MSIS_STEREO_COSCHEDULE='1',STAGE1_MSIS_ASYNC_READBACK='1',
        STAGE1_MSIS_EXTERNAL_PREVIEW='1',STAGE1_SPECTATOR_HZ='20',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',
        ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('STAGE2_TEST_PUBLISH_DELAY_MS',None)
    processes=[]
    summary=dict(case=args.case,feedback_source=args.feedback_source,domain=args.domain,completed=False,
                 truth_role='explicit control comparison' if args.feedback_source=='truth' else 'recorded only for offline evaluation',
                 startup='physically supported in both arms; released by service after admissible feedback',
                 bench_reference_may_pause=args.resume_bench_task,
                 ping360_relative=args.ping360_relative,stereo_rate_hz=args.stereo_rate_hz,relative_window_frames=args.relative_window_frames if args.ping360_relative else None,
                 strict_visual_temporal=args.strict_visual_temporal,visual_ransac_budget_gate=args.visual_ransac_budget_gate,
                 msis_sector_bins=args.msis_sector_bins,
                 imu_conditioned_msis=args.imu_conditioned_msis,relative_sonar_only=args.relative_sonar_only,
                 msis_beam_rate_hz=args.msis_beam_rate_hz,metric_qualification='requires_offline_score',bench_pinned_prefix=args.bench_pinned_prefix,
                 table_b_lockpoint_acceptance=False,native_lm=args.native_lm,imu_noise_vectors=args.imu_noise_vectors,
                 sim_imu_density=args.sim_imu_density,sim_static_bias_diagnostic=args.sim_static_bias_diagnostic,
                 preserve_rotation_only_translation=args.preserve_rotation_only_translation,
                 injected_fault='withhold_left_sensor_for_4s_at_task_plus_3s' if args.fault_left_camera else None)
    if headless_truth:
        summary.update(physics_only=True, disabled_sensors=['camera_left','camera_right','msis'])
    if b1_fiducial:
        summary['estimator_source']='b1_surveyed_apriltag_stereo'
    try:
        scene,assets,cfg=config_snapshot(out,args)
        if snapshot_extra is not None:
            snapshot_extra(cfg)
        bridge=CLOCK/'bridge-install'
        binary='stonefish_simulator_nogpu' if headless_truth else 'stonefish_simulator'
        sim=bridge/'lib/stonefish_ros2'/binary
        os.environ['LD_LIBRARY_PATH']=f'{bridge}/lib:{os.environ.get("LD_LIBRARY_PATH","")}'
        with (out/'run.log').open('x',buffering=1) as log:
            launch=lambda name,argv,env=None: spawn(log,processes,name,[str(x) for x in argv],env)
            fault_topics=['/stage2/fault/left_image'] if args.fault_left_camera else []
            if args.ping360_relative:
                fault_topics.append('/stage2_acoustic/relative_xy')
            topics=([topic for topic in TOPICS if not topic.startswith(('/bluerov2/stereo/', '/bluerov2/msis/',
                                                                      '/stage2_vio/'))]
                    if headless_truth else TOPICS)
            launch('bag',['ros2','bag','record','--storage','sqlite3','-o',out/'raw',*topics,*fault_topics,*extra_topics])
            if args.ping360_relative:
                front=[sys.executable,ROOT/'stage2/ping360_stream.py',out,out/'ping360.jsonl',
                       '--sector',*args.msis_sector_bins]
                if args.imu_conditioned_msis:
                    front.append('--condition-on-sim-rotation')
                launch('ping360',front)
            if args.fault_left_camera:
                launch('camera_fault',[sys.executable,HERE/'fault_left_camera.py',out/'camera-fault.jsonl'])
            launch('allocator',['ros2','launch','stonefish_thruster_manager','thruster_manager.launch.py',
                                'vehicle_name:=bluerov2','use_sim_time:=true'])
            route=[sys.executable,ROOT/'stage2/feedback_contract_node.py','--feedback-source',args.feedback_source,
                   '--trace',out/'feedback.jsonl','--publish-svin2-pressure']
            if args.feedback_source=='truth':
                route.append('--truth-comparison')
            else:
                if b1_fiducial:
                    route += ['--fusion-odom','/stage3/b1_fiducial/odometry',
                              '--fusion-status','/stage3/b1_fiducial/quality']
                else:
                    route += ['--svin2-status','/stage2_vio/stage2_state_quality','--allow-status-covariance']
                native_build=NATIVE.parents[3]/'build'
                libs=ROOT/'.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib'
                env={'STAGE2_PUBLISH_COVARIANCE':'1','STAGE2_VIO_STARTUP_MODE':'supported_stationary',
                     'STAGE2_DEPTH_FACTOR_TRACE':'1','STAGE2_MSIS_TRACE':'1',
                     'LD_LIBRARY_PATH':f'{native_build}:{libs}:{os.environ["LD_LIBRARY_PATH"]}'}
                if full_qr_native is not None:
                    env['STAGE2_SQRT_FULL_TARGET_QR']='1'
                if args.trace_native:
                    env.update(STAGE2_VIO_STATE_TRACE='1', STAGE2_COVARIANCE_TRACE='1',STAGE2_SONAR_FACTOR_TRACE='1',
                               STAGE2_VISUAL_ASSOCIATION_TRACE='1', STAGE2_VIO_SOLVER_TRACE='1')
                if args.preserve_rotation_only_translation:
                    env['STAGE2_VIO_PRESERVE_ROTATION_ONLY_TRANSLATION']='1'
                if args.ping360_relative:
                    env.update(STAGE2_RELATIVE_XY_STREAM='1',STAGE2_RELATIVE_XY_MODE=args.ping360_relative)
                if args.strict_visual_temporal:
                    env['STAGE2_VIO_FAIL_CLOSED_TEMPORAL']='1'
                if args.visual_ransac_budget_gate:
                    env['STAGE2_VIO_RANSAC_BUDGET_GATE']='1'
                if args.bench_pinned_prefix:
                    env['STAGE2_VIO_BENCH_PINNED']='verified_fixture_prefix_3s'
                if args.native_lm:
                    env['STAGE2_VIO_LM']='1'
                if args.square_root:
                    env['STAGE2_SQUARE_ROOT_COVARIANCE']='1'
                if args.horizontal_marginals:
                    env['STAGE2_HORIZONTAL_MARGINALS']='1'
                    route.append('--horizontal-marginals')
                if args.joint_sonar:
                    env['STAGE2_JOINT_SONAR_RANGE']='1'
                if args.backward_rank:
                    env['STAGE2_SQRT_BACKWARD_RANK']='1'
                if args.covariance_target_qr:
                    env['STAGE2_SQRT_TARGET_QR']='1'
                left_topic='/stage2/fault/left_image' if args.fault_left_camera else '/bluerov2/stereo/left/image_color'
                launch('svin2',[full_qr_native or NATIVE,'--ros-args','-r','__ns:=/stage2_vio','-p','use_sim_time:=true',
                    '-r','/tf:=/stage2_vio/private_tf','-r','/tf_static:=/stage2_vio/private_tf_static',
                    '-p',f'config_filename:={cfg}/svin2-application.yaml','-p','synchronized_compressed_images:=false',
                    '-r',f'camera0:={left_topic}','-r','camera1:=/bluerov2/stereo/right/image_color',
                    '-r','imu:=/bluerov2/imu','-p','depth_pressure_topic:=/stage2/feedback/svin2_pressure',
                    '-p','depth_pressure_model:=stonefish_gauge','-p','depth_pressure_frame:=bluerov2/pressure',
                    '-p','depth_water_density_kg_m3:=1031.0','-p','depth_gravity_m_s2:=9.81',
                    '-p','depth_pressure_trace:=true',
                    '-p','sonar_beam_model:=stonefish_msis_b0','-p','sonar_beam_frame:=bluerov2/msis',
                    *(['-p','sonar_beam_topic:=/stage2_vio/private_unused_range'] if args.relative_sonar_only else []),
                    '-p','sonar_beam_threshold_u8:=18','-p','sonar_beam_near_limit_m:=8.0',
                    '-p','sonar_beam_min_run:=3','-p','sonar_beam_trace:=true'],env)
                summary['svin2_sha256']=sha256((full_qr_native or NATIVE).read_bytes()).hexdigest()
                summary['joint_sonar_factor']=args.joint_sonar
                summary['direct_backward_rank']=args.backward_rank
                summary['covariance_algorithm']=('full_target_qr' if full_qr_native is not None
                                                    else 'horizontal_sparse_target_qr' if args.covariance_target_qr
                                                    else 'horizontal_square_root' if args.horizontal_marginals
                                                    else 'square_root' if args.square_root else 'schur')
            launch('router',route)
            pilot=launch('pilot',[sys.executable,pilot_script or HERE/'pilot.py','--feedback-source',args.feedback_source,
                                  '--config',cfg,'--trace',out/'pilot.jsonl',
                                  *(['--resume-bench-task'] if args.resume_bench_task else [])])
            graphics=[] if headless_truth else ['640','480','low']
            launch('stonefish',[sim,assets,scene,'100.0',*graphics,'--ros-args','-r','__ns:=/stage1_sim',
                                '-p','use_sim_time:=true'])
            launch('graph',[sys.executable,HERE/'capture_graph.py',out/'graph.json'])
            end=time.monotonic()+65
            if wall_timeout_s is not None:
                end=time.monotonic()+wall_timeout_s
            while pilot.poll() is None and time.monotonic()<end:
                dead=[(k,p.returncode) for k,p in processes if k not in ('pilot','graph') and p.poll() is not None]
                if dead:
                    raise RuntimeError(f'graph exited early: {dead}')
                time.sleep(.05)
            if pilot.poll()!=0:
                raise RuntimeError(f'pilot did not complete: {pilot.poll()}')
            events=[json.loads(x) for x in (out/'pilot.jsonl').read_text().splitlines()]
            terminal=next((x for x in reversed(events) if x['event']=='run_finished'),None)
            summary['trial_run_completed']=terminal is not None
            summary['tracking_loss_count']=terminal['loss_count'] if terminal else None
            summary['tracking_recovery_count']=terminal['recovery_count'] if terminal else None
            summary['completed']=terminal is not None and terminal.get('task_reference_completed') is True
            if args.bench_pinned_prefix:
                release=next((x['source_ns'] for x in events if x['event']=='support_release_requested'),None)
                stamps=[int(m) for m in re.findall(r'\[STAGE2_BENCH_FIXTURE\] source_ns=(\d+)',
                                                    (out/'run.log').read_text())]
                boundary_valid=bool(stamps and release and max(stamps)<release)
                summary['bench_pin_source_audit']=dict(constrained_frames=len(stamps),
                                                       last_constrained_ns=max(stamps,default=None),
                                                       support_release_requested_ns=release,
                                                       strictly_before_release=boundary_valid)
                if not boundary_valid:
                    summary['completed']=False
                    raise RuntimeError('verified pinned-prefix source trace missing or crossed actual support release')
            if not summary['completed']:
                summary['failure']='pilot finished capture, but selected feedback lost control validity'
            if full_qr_native is not None and 'STAGE2_COVARIANCE_SQRT_FULL_TARGET_QR enabled=1' not in (out/'run.log').read_text():
                summary['completed']=False
                raise RuntimeError('requested full-state QR marker missing')
            if args.covariance_target_qr and 'STAGE2_COVARIANCE_SQRT_TARGET_QR' not in (out/'run.log').read_text():
                summary['completed']=False
                raise RuntimeError('requested covariance QR evidence missing from native initialization')
    except (OSError,ValueError,RuntimeError) as exc:
        summary['failure']=str(exc)
    finally:
        # Stop the recorder last so it sees terminal pilot and command state.
        exits={}
        for name,proc in reversed(processes):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
            try:
                exits[name]=proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                exits[name]=proc.wait(timeout=5)
        summary['process_exit']=exits
        summary['capture_complete']=(out/'raw/metadata.yaml').is_file()
        summary['completed']=summary['completed'] and summary['capture_complete']
        (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
        if not summary['completed']:
            out.rename(failed)
            out=failed
    print(out,flush=True)
    return int(not summary['completed'])


if __name__=='__main__':
    raise SystemExit(main())
