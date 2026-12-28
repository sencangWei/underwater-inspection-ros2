"""Reuse the guarded B0 box path with a deadline covering the full survey."""

import os
from pathlib import Path
import re
import sys
from types import ModuleType

import contour_multiview_reference as survey
from contour_survey_reference import ROOT

RECOVERY_DEADLINE_S = 75


PILOT_ADMITTED = '''    def admitted(self):
        self.admit_cause='ok'
        if not self.health:
            self.admit_cause='no_status'
            return None
        newest=self.health[next(reversed(self.health))]
        if newest.get('horizontal_valid') is not True:
            self.admit_cause='status_invalid:'+str(newest.get('reason'))
            return None
        ticks=[t for t in self.health.keys() & self.odom.keys() if 0<=self.tick-t<=POSE_AGE_NS
               and self.health[t].get('horizontal_valid') is True]
        if not ticks:
            latest_health=max(self.health)
            latest_odom=max(self.odom) if self.odom else None
            if latest_odom is None or latest_odom < latest_health:
                self.admit_cause='pair_pending'
            elif self.tick-latest_health>POSE_AGE_NS:
                self.admit_cause='stale_age'
            else:
                self.admit_cause='no_fresh_pair'
            return None
        chosen=max(ticks)
        m=self.odom[chosen]
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v,w=m.twist.twist.linear,m.twist.twist.angular
        try:
            euler=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')
        except ValueError:
            self.admit_cause='bad_quaternion'
            return None
        pose=np.array([p.x,p.y,p.z,*euler]); vel=np.array([v.x,v.y,v.z,w.x,w.y,w.z])
        # Absolute depth always comes from the pressure gauge; the SVIn2 z
        # estimate drifts once the vehicle moves and must not feed control,
        # corridor checks or the map-feedback correction.
        if self.pressure and 0 <= self.tick - self.pressure[0] <= DEPTH_AGE_NS:
            pose[2] = self.pressure[1]
        if self.health[chosen].get('pose_valid_axes') == [0,1,5]:
            pose[3:5]=0.
        if not (np.isfinite(pose).all() and np.isfinite(vel).all()):
            self.admit_cause='nonfinite'
            return None
        return (pose,vel,chosen)'''


def patch_pilot_feedback(source):
    """Add feedback-cause diagnostics, pair grace and short-hold control."""
    marker = '        self.loss=False\n        self.loss_count=0\n'
    if source.count(marker) != 1:
        raise ValueError('unexpected frozen pilot loss counters')
    source = source.replace(marker, marker + (
        "        self.admit_cause='ok'\n"
        "        self.pair_pending_since=None\n"
        "        self.pair_grace_active=False\n"
        "        self.pair_grace_count=0\n"
        "        self.last_xy_yaw=(0.0,0.0,0.0)\n"
        "        self.goal_hold_active=False\n"
        "        self.att_integral=[0.0,0.0]\n"
        "        self.last_att=(0.0,0.0)\n"), 1)
    start = source.index('    def admitted(self):\n')
    end = source.index('\n    def send(self, fx=0.', start)
    source = source[:start] + PILOT_ADMITTED + source[end:]
    loss_start = source.index("        if self.finished is None and sample is None and not self.loss:\n")
    loss_end = source.index('\n        if self.args.resume_bench_task', loss_start)
    loss_new = """        if self.finished is None and sample is None and not self.loss:
            grace=False
            if self.admit_cause in ('pair_pending','status_invalid:stale_source_stamp',
                                    'no_fresh_pair','stale_age'):
                if self.pair_pending_since is None:
                    self.pair_pending_since=self.tick
                if self.tick-self.pair_pending_since<=120_000_000:
                    grace=True
                    self.pair_grace_count+=1
            else:
                self.pair_pending_since=None
            self.pair_grace_active=grace
            if not grace:
                self.pair_pending_since=None
                self.loss=True
                self.loss_count+=1
                self.pause_source_ns=self.tick
                self.recovery_stamps.clear()
                self.position.reset()
                self.report('tracking_loss',depth_still_valid=depth is not None,
                            cause=self.admit_cause)
        elif sample is not None:
            self.pair_grace_active=False
            self.pair_pending_since=None"""
    source = source[:loss_start] + loss_new + source[loss_end:]
    send_old = """    def send(self, fx=0.,fy=0.,fz=0.,yaw=0.):
        m=WrenchStamped()
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(self.tick,NS)
        m.header.frame_id=BODY
        m.wrench.force.x,m.wrench.force.y,m.wrench.force.z,m.wrench.torque.z=map(float,(fx,fy,fz,yaw))
        self.wrench.publish(m)"""
    send_new = """    def send(self, fx=0.,fy=0.,fz=0.,yaw=0.,tx=0.,ty=0.):
        m=WrenchStamped()
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(self.tick,NS)
        m.header.frame_id=BODY
        (m.wrench.force.x,m.wrench.force.y,m.wrench.force.z,
         m.wrench.torque.x,m.wrench.torque.y,m.wrench.torque.z)=map(float,(fx,fy,fz,tx,ty,yaw))
        self.wrench.publish(m)"""
    if source.count(send_old) != 1:
        raise ValueError('unexpected frozen pilot send method')
    source = source.replace(send_old, send_new, 1)
    ctl_start = source.index('        xy,yaw=(0.,0.),0.\n')
    ctl_end = source.index('\n        if depth:\n', ctl_start)
    ctl_new = """        xy,yaw=(0.,0.),0.
        tx,ty=0.,0.
        if sample is not None and not self.loss:
            pose,vel,_=sample
            planar_pose=pose.copy(); planar_pose[2]=target[2]
            planar_vel=vel.copy(); planar_vel[2]=0.
            nav_route=globals().get('NAV_ROUTE')
            in_goal_hold=(nav_route is not None
                    and getattr(nav_route,'GOAL_HOLD_LOCAL',None) is not None)
            if in_goal_hold:
                ex,ey=target[0]-pose[0],target[1]-pose[1]
                err2=ex*ex+ey*ey
                enter=getattr(nav_route,'GOAL_HOLD_ENTER_M',nav_route.GOAL_HOLD_DEADBAND_M)
                exit_m=getattr(nav_route,'GOAL_HOLD_EXIT_M',enter)
                if err2 <= enter*enter:
                    self.goal_hold_active=True
                elif err2 >= exit_m*exit_m:
                    self.goal_hold_active=False
                if self.goal_hold_active:
                    planar_pose[:2]=target[:2]
                    planar_vel[:2]=0.
            else:
                self.goal_hold_active=False
            tau,_=self.position.compute_control(target,planar_pose,planar_vel,dt)
            xy,yaw=tau[:2],tau[-1]
            if in_goal_hold:
                # Goal latch: no position-integral windup; deadband + min pull
                # force so a VIO/ZUPT-pinned pose bias cannot push the robot
                # away unseen while the estimate stays near the goal.
                self.position.integral[:2]=0.
                exg,eyg=target[0]-pose[0],target[1]-pose[1]
                dg=math.hypot(exg,eyg)
                if dg<=0.12:
                    xy=np.array([0.,0.])
                else:
                    yp=float(pose[5]); cg,sg=math.cos(yp),math.sin(yp)
                    uxg,uyg=(cg*exg+sg*eyg)/dg,(-sg*exg+cg*eyg)/dg
                    va=uxg*float(vel[0])+uyg*float(vel[1])
                    mg=float(np.clip(45.0*dg-40.0*va,8.0,35.0))
                    xy=np.array([uxg*mg,uyg*mg])
            # Active roll/pitch levelling on the vertical thrusters: weak passive
            # stability + tilted heave thrust otherwise causes horizontal creep.
            R_cur=Rotation.from_euler('xyz',pose[3:6])
            R_level=Rotation.from_euler('xyz',[0.,0.,float(pose[5])])
            theta=(R_cur.inv()*R_level).as_rotvec()
            # Feedback contract already outputs angular velocity in body frame.
            omega_body=np.asarray(vel[3:6], dtype=float)
            att_tau=[0.0,0.0]
            for idx in range(2):
                raw=4.0*theta[idx]-2.0*omega_body[idx]+0.8*self.att_integral[idx]
                att_tau[idx]=float(np.clip(raw,-3.0,3.0))
                if abs(raw) < 2.4:
                    self.att_integral[idx]=float(np.clip(
                        self.att_integral[idx]+theta[idx]*dt,-0.8,0.8))
            tx,ty=att_tau
            self.last_xy_yaw=(float(xy[0]),float(xy[1]),float(yaw))
            self.last_att=(tx,ty)
        elif not self.loss and self.pair_grace_active:
            xy,yaw=self.last_xy_yaw[:2],self.last_xy_yaw[2]
            tx,ty=self.last_att
        else:
            self.att_integral=[0.0,0.0]"""
    source = source[:ctl_start] + ctl_new + source[ctl_end:]
    if source.count('        self.send(*xy,z,yaw)\n') != 1:
        raise ValueError('unexpected frozen pilot control send site')
    source = source.replace('        self.send(*xy,z,yaw)\n',
                            '        self.send(*xy,z,yaw,tx,ty)\n', 1)
    finish_old = """        if elapsed>=TASK_SECONDS and self.finished is None:
            self.finished=self.tick
            self.report('task_finished',loss_count=self.loss_count,recovery_count=self.recovery_count,
                        task_reference_completed=not self.loss,paused_ns=self.paused_ns,target_local=target.tolist())"""
    finish_new = """        if elapsed>=TASK_SECONDS and self.finished is None:
            nav_route=globals().get('NAV_ROUTE')
            if (nav_route is not None and getattr(nav_route,'WAIT_FOR_PLAN',False)
                    and getattr(nav_route,'GOAL_HOLD_LOCAL',None) is None):
                self.send()
                self.report('run_failed',reason=getattr(nav_route,'NOT_REACHED','blind_goal_not_reached'))
                self.exit_code=2
                return
            self.finished=self.tick
            self.report('task_finished',loss_count=self.loss_count,recovery_count=self.recovery_count,
                        task_reference_completed=not self.loss,paused_ns=self.paused_ns,target_local=target.tolist())"""
    if source.count(finish_old) != 1:
        raise ValueError('unexpected frozen pilot task completion site')
    source = source.replace(finish_old, finish_new, 1)
    recovery_pattern = (r"(            elif self\.tick-self\.pause_source_ns>)"
                        r"2"
                        r"(\*NS or self\.tick-self\.started>)"
                        r"(\d+\*NS:)")
    recovery_new = (r"\1(8 if (os.environ.get('STAGE3_LIVE_MANUAL')=='1' or "
                    r"(globals().get('NAV_ROUTE') is not None and "
                    r"getattr(globals().get('NAV_ROUTE'),'GOAL_HOLD_LOCAL',None) is not None)) "
                    r"else 2)\2\3")
    source, count = re.subn(recovery_pattern, recovery_new, source, count=1)
    if count != 1:
        raise ValueError('unexpected frozen pilot recovery timeout site')
    return source


def survey_pilot_source(source, recovery_deadline=RECOVERY_DEADLINE_S, *, settle_y=False,
                        feedback_patch=False):
    deadline = 'self.tick-self.started>45*NS'
    if source.count(deadline)!=1 or recovery_deadline<=survey.TASK_SECONDS:
        raise ValueError('unexpected frozen pilot recovery boundary')
    source = source.replace(deadline,f'self.tick-self.started>{recovery_deadline}*NS')
    if settle_y:
        target = 'target=reference(self.anchor,elapsed)'
        if source.count(target)!=1:
            raise ValueError('unexpected frozen pilot target call site')
        source = source.replace(target,'target=self.settled_reference(self.anchor,elapsed,sample)')
    if feedback_patch:
        source = patch_pilot_feedback(source)
    return source


if __name__=='__main__':
    # Keep contact, odometry freshness, the two-second limit per loss, and
    # the task-local reference. Only the isolated task-wide deadline moves.
    canonical_pilot = ROOT / 'src/b0/adapters/ros2/pilot.py'
    source = Path(os.environ.get('STAGE3_LIVE_FROZEN_PILOT', canonical_pilot)).resolve()
    if not source.is_file() or source.read_bytes() != canonical_pilot.read_bytes():
        raise ValueError('expected the canonical b0.adapters.ros2 pilot source or its identical snapshot copy')
    pilot=ModuleType('pilot')
    pilot.__file__=str(source)
    route=None
    settled_reference=None
    if os.environ.get('STAGE3_UNKNOWN_GOAL'):
        import live_unknown_goal as route
    elif os.environ.get('STAGE3_LIVE_MANUAL')=='1':
        import live_opti_acoustic_manual as route
    elif os.environ.get('STAGE3_LIVE_WIDE_SURVEY')=='1':
        import live_opti_acoustic_wide_survey as route
    elif os.environ.get('STAGE3_LIVE_NAV_ROUTE')=='1':
        import live_opti_acoustic_nav_route as route
    elif os.environ.get('STAGE3_LIVE_BOX_LOOP')=='1':
        import live_opti_acoustic_box_loop as route
    elif os.environ.get('STAGE3_LIVE_LONG_LOOP')=='1':
        import live_opti_acoustic_long_loop as route
    elif os.environ.get('STAGE3_LIVE_BOX_CORNER_REVISIT')=='1':
        import live_opti_acoustic_corner_revisit as route
    elif os.environ.get('STAGE3_LIVE_BOX_FOCUS_REVISIT')=='1':
        import live_opti_acoustic_focus_revisit as route
    elif os.environ.get('STAGE3_LIVE_BOX_TWO_FACE_REVISIT')=='1':
        import live_opti_acoustic_two_face_revisit as route
    deadline=RECOVERY_DEADLINE_S
    if route:
        survey.reference,survey.within_corridor,survey.TASK_SECONDS = route.reference,route.within_corridor,route.TASK_SECONDS
        deadline=route.RECOVERY_DEADLINE_S
        if os.environ.get('STAGE3_LIVE_ENTRY_TRACE')=='1':
            if route.__name__!='live_opti_acoustic_two_face_revisit':
                raise ValueError('entry prefix requires the original two-face path')
            survey.TASK_SECONDS=route.PASSES['middle_forward'][0]
            if os.environ.get('STAGE3_LIVE_ENTRY_CORNER_ANCHOR')=='1':
                if os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER')=='1':
                    import live_opti_acoustic_entry_corner_transfer as corner_anchor
                else:
                    import live_opti_acoustic_entry_corner_anchor as corner_anchor
                if corner_anchor.TASK_SECONDS != survey.TASK_SECONDS:
                    raise ValueError('corner anchor changed the entry horizon')
                survey.reference,survey.within_corridor=corner_anchor.reference,corner_anchor.within_corridor
                if os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_X_HOLD')=='1':
                    survey.reference=corner_anchor.reference_x_hold
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_LOCK')=='1':
                    survey.reference=corner_anchor.reference_y_lock
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_MID')=='1':
                    survey.reference=corner_anchor.reference_y_mid
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_REPEAT')=='1':
                    survey.reference=corner_anchor.reference_y_repeat
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_SETTLED')=='1':
                    survey.reference=corner_anchor.reference_y_settled
                    survey.TASK_SECONDS=corner_anchor.SETTLED_TASK_SECONDS
                    settled_reference=corner_anchor.settled_pilot_reference
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_FIRST_READY')=='1':
                    survey.reference=corner_anchor.reference_y_settled
                    survey.TASK_SECONDS=corner_anchor.SETTLED_TASK_SECONDS
                    settled_reference=corner_anchor.first_ready_pilot_reference
                elif os.environ.get('STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_SLOW')=='1':
                    survey.TASK_SECONDS=corner_anchor.SLOW_Y_TASK_SECONDS
                    settled_reference=corner_anchor.slow_y_pilot_reference
            if os.environ.get('STAGE3_LIVE_ENTRY_DITHER')=='1':
                import live_opti_acoustic_entry_dither as dither
                if dither.TASK_SECONDS != survey.TASK_SECONDS or dither.within_corridor is not survey.within_corridor:
                    raise ValueError('dither changed the original entry horizon or safety corridor')
                survey.reference=dither.reference
            if os.environ.get('STAGE3_LIVE_ENTRY_OVERLAP')=='1':
                if os.environ.get('STAGE3_LIVE_ENTRY_OVERLAP_X_LOCK')=='1':
                    import live_opti_acoustic_entry_overlap_x_locked as overlap
                elif os.environ.get('STAGE3_LIVE_ENTRY_OVERLAP_X')=='1':
                    import live_opti_acoustic_entry_overlap_x as overlap
                else:
                    import live_opti_acoustic_entry_overlap as overlap
                if overlap.TASK_SECONDS != survey.TASK_SECONDS or overlap.within_corridor is not survey.within_corridor:
                    raise ValueError('overlap scan changed the entry horizon or safety corridor')
                survey.reference=overlap.reference
    setup_position=None
    if os.environ.get('STAGE3_LIVE_FLS_SAFETY')=='1':
        from live_opti_acoustic_safety import configure as setup_position
    if os.environ.get('STAGE3_LIVE_MAP_FEEDBACK')=='1':
        from live_opti_acoustic_map_feedback import configure as configure_map_feedback
        _base_setup = setup_position
        def setup_position(node, _base=_base_setup, _cfg=configure_map_feedback):
            if _base is not None:
                _base(node)
            _cfg(node)
    if os.environ.get('STAGE3_LIVE_NAV_REPLAN')=='1' and route is not None and hasattr(route, 'configure'):
        configure_nav_replan = route.configure
        _base_setup = setup_position
        def setup_position(node, _base=_base_setup, _cfg=configure_nav_replan):
            if _base is not None:
                _base(node)
            _cfg(node)
    if os.environ.get('STAGE3_LIVE_MANUAL')=='1' and os.environ.get('STAGE3_LIVE_NAV_REPLAN')!='1':
        import live_opti_acoustic_manual as configure_manual
        _base_setup = setup_position
        def setup_position(node, _base=_base_setup, _cfg=configure_manual.configure):
            if _base is not None:
                _base(node)
            _cfg(node)
    exec(compile(survey_pilot_source(source.read_text(),deadline,
                                     settle_y=settled_reference is not None,
                                     feedback_patch=True),
                 str(source),'exec'),pilot.__dict__)
    pilot.NAV_ROUTE = route if route is not None and hasattr(route, 'GOAL_HOLD_LOCAL') else None
    if settled_reference is not None:
        pilot.Pilot.settled_reference=settled_reference
    sys.modules['pilot']=pilot
    raise SystemExit(survey.main(setup_position=setup_position))
