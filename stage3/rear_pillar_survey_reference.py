"""Simulation survey: physically look at the B0 main pillar from three sides."""

from math import cos, pi, sin
import os
from pathlib import Path
import sys
from types import ModuleType

import numpy as np

import contour_multiview_reference as pilot

TASK_SECONDS = 88.
# Rendered B0 main pillar relative to the north-facing startup pose.
PILLAR_FWD_M = 3.85
RADIUS_M = 2.13
FRONT_STATION_S = 27.
REAR_STATION_S = 81.
RECOVERY_END_S = 100
SIDE_TURN_END_S = 100.
SIDE_SWEEP_END_S = 136.
SIDE_TASK_SECONDS = 143.
SIDE_RECOVERY_END_S = 156
ANGLED_STATIONS = np.array([
    # source seconds, down offset from start, yaw offset from radial look
    (0., 0., 0.),
    (22., -.32, 0.),
    (34., -.32, -.24),
    (54., -.32, .30),
    (74., .38, -.25),
    (TASK_SECONDS, .38, -.25),
])


RING_RADIUS_M = 1.76
RING_START = 24.
LAP_S = 84.
DESCENT_S = 12.
LOWER_START = RING_START + LAP_S + DESCENT_S
RING_SECONDS = LOWER_START + LAP_S + 5.
RING_RECOVERY = int(RING_SECONDS + 35)


def ring_reference(anchor, elapsed):
    """Two inward-looking laps with overlap at the same azimuths."""
    def ease(v):
        return .5-.5*cos(pi*min(1.,max(0.,v)))

    def lap(t):
        # Linear travel with a four-second acceleration/deceleration ramp.
        t = min(LAP_S,max(0.,t))
        if t < 4.:
            return t*t/8.
        if t > LAP_S-4.:
            return LAP_S-4.-(LAP_S-t)**2/8.
        return t-2.

    approach = ease(elapsed/RING_START)
    phase = 2*pi*(lap(elapsed-RING_START)+lap(elapsed-LOWER_START))/(LAP_S-4.)
    fwd = (PILLAR_FWD_M-RING_RADIUS_M)*approach + RING_RADIUS_M*(1.-cos(phase))
    right = RING_RADIUS_M*sin(phase)
    down = -.18*approach + .36*ease((elapsed-RING_START-LAP_S)/DESCENT_S)
    c,s = cos(anchor[3]),sin(anchor[3])
    return np.array([anchor[0]+c*fwd-s*right,anchor[1]+s*fwd+c*right,
                     anchor[2]+down,anchor[3]-phase])


def ring_corridor(anchor, pose):
    x,y = pose[:2]-anchor[:2]
    c,s = cos(anchor[3]),sin(anchor[3])
    f,r = c*x+s*y,-s*x+c*y
    # Same B0 fixture, with the west leg passing the rectangular crate.
    crate_gap = np.hypot(max(0.,abs(f-2.15)-.55),max(0.,abs(r+2.6)-.55))
    return (-.35<=f<=6.31 and abs(r)<=2.72 and abs(pose[2]-anchor[2])<=.55
            and np.hypot(f-PILLAR_FWD_M,r)>=1.42
            and np.hypot(f-6.15,r-2.5)>=1.1 and crate_gap>=.55)


def source_with_rear_survey_window(source, *, side_scan=False, rings=False):
    """Give the longer scripted survey its own clock, not a wider pose gate."""
    old = 'self.tick-self.started>45*NS'
    if source.count(old) != 1:
        raise ValueError('expected the original benchmark recovery deadline')
    deadline = RING_RECOVERY if rings else SIDE_RECOVERY_END_S if side_scan else RECOVERY_END_S
    return source.replace(old, f'self.tick-self.started>{deadline}*NS')


def reference(anchor, elapsed, *, angled=False):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    if t < FRONT_STATION_S:
        ease = .5-.5*cos(pi*min(t/22., 1.))
        fwd, right, yaw = (PILLAR_FWD_M-RADIUS_M)*ease, 0., 0.
    else:
        # Travel the east arc with forward stereo pointing inward. Ease
        # into and out of it, and finish facing the rear physical surface.
        progress = (t-FRONT_STATION_S)/(REAR_STATION_S-FRONT_STATION_S)
        u = float(np.clip(progress, 0., 1.))
        phase = pi*(u-sin(2*pi*u)/(2*pi))
        fwd, right, yaw = PILLAR_FWD_M-RADIUS_M*cos(phase), RADIUS_M*sin(phase), -phase
    down = 0.
    if angled:
        j = int(np.clip(np.searchsorted(ANGLED_STATIONS[:, 0], t, side='right')-1, 0, len(ANGLED_STATIONS)-2))
        a,b = ANGLED_STATIONS[j:j+2]
        eased = .5-.5*cos(pi*(t-a[0])/(b[0]-a[0]))
        down, offset = a[1:]+eased*(b[1:]-a[1:])
        yaw += offset
    c, s = cos(anchor[3]), sin(anchor[3])
    return np.array((anchor[0]+c*fwd-s*right, anchor[1]+s*fwd+c*right, anchor[2]+down, anchor[3]+yaw))



def side_scan_reference(anchor, elapsed):
    """Keep the original optical pass, then return tangentially on the rear arc."""
    if elapsed <= TASK_SECONDS:
        return reference(anchor, elapsed)
    t = min(float(elapsed), SIDE_TASK_SECONDS)
    turn = min((t-TASK_SECONDS)/(SIDE_TURN_END_S-TASK_SECONDS), 1.)
    sweep = float(np.clip((t-SIDE_TURN_END_S)/(SIDE_SWEEP_END_S-SIDE_TURN_END_S), 0., 1.))
    phase = pi - .37*pi*(.5-.5*cos(pi*sweep))
    forward = PILLAR_FWD_M - RADIUS_M*cos(phase)
    right = RADIUS_M*sin(phase)
    # A rear-to-east tangent puts the pillar on the right of the robot.
    yaw = -phase - .5*pi*(.5-.5*cos(pi*turn))
    c,s = cos(anchor[3]),sin(anchor[3])
    return np.array((anchor[0]+c*forward-s*right, anchor[1]+s*forward+c*right,
                     anchor[2], anchor[3]+yaw))

def within_corridor(anchor, pose, *, angled=False):
    x, y = pose[:2]-anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    fwd, right = c*x+s*y, -s*x+c*y
    distance = np.hypot(fwd-PILLAR_FWD_M, right)
    down_min, down_max = (-.60,.66) if angled else (-.45,.45)
    return (-.35 <= fwd <= 6.31 and -.40 <= right <= 2.72
            and down_min <= pose[2]-anchor[2] <= down_max and distance >= 1.42)


def main():
    if os.environ.get('STAGE3_REAR_PILLAR_SURVEY') != '1':
        raise SystemExit('use the isolated B0 rear-pillar survey runner')
    # The original Phase 2 pilot file remains untouched. The survey process
    # imports the frozen copy with only its total scripted-run deadline changed.
    path = Path(os.environ['STAGE3_REAR_PILOT_SOURCE'])
    isolated = ModuleType('pilot')
    isolated.__file__ = str(path)
    side_scan = os.environ.get('STAGE3_REAR_PILLAR_SIDE_SCAN') == '1'
    rings = os.environ.get('STAGE3_REAR_RINGS') == '1'
    site = rings and os.environ.get('STAGE3_SITE_SURVEY') == '1'
    source = source_with_rear_survey_window(path.read_text(), side_scan=side_scan, rings=rings)
    if site:
        if os.environ.get('STAGE3_SONAR_SWEEP') == '1':
            import sonar_sweep_reference as survey
        else:
            import site_survey_reference as survey
        source = source.replace(f'self.tick-self.started>{RING_RECOVERY}*NS',
                                f'self.tick-self.started>{survey.SECONDS+35}*NS')
    exec(compile(source, str(path), 'exec'),
         isolated.__dict__)
    sys.modules['pilot'] = isolated
    angled = os.environ.get('STAGE3_REAR_PILLAR_ANGLED') == '1'
    pilot.reference = side_scan_reference if side_scan else lambda anchor,elapsed: reference(anchor,elapsed,angled=angled)
    pilot.within_corridor = lambda anchor,pose: within_corridor(anchor,pose,angled=angled)
    pilot.TASK_SECONDS = SIDE_TASK_SECONDS if side_scan else TASK_SECONDS
    if rings:
        pilot.reference = ring_reference
        pilot.within_corridor = ring_corridor
        pilot.TASK_SECONDS = RING_START if os.environ.get("STAGE3_PILLAR_ENTRY_ONLY") == "1" else RING_SECONDS
        if site:
            pilot.reference = survey.reference
            pilot.within_corridor = survey.corridor
            pilot.TASK_SECONDS = survey.SECONDS
            guarded = os.environ.get('STAGE3_GUARDED_SWEEP')
            if os.environ.get('STAGE3_SONAR_SWEEP') == '1' and guarded in survey.GUARDED_END:
                if guarded=='area' and os.environ.get('STAGE3_LOCAL_PASSAGE'):
                    from local_passage import DURATION
                    from local_passage_pilot import configure as configure_local
                    run = Path(os.environ['STAGE3_LOCAL_PASSAGE'])
                    pilot.reference = lambda anchor, elapsed: anchor.copy()
                    pilot.TASK_SECONDS = int(os.environ.get("STAGE3_LAUNCH_DURATION",DURATION))
                    pilot.within_corridor = survey.corridor
                    return pilot.main(setup_position=lambda node: configure_local(node,run))
                from sweep_wall import configure
                pilot.reference = survey.wall_reference
                pilot.TASK_SECONDS = survey.GUARDED_END[guarded]
                if guarded=='detour':
                    from native_fls.live_detour import configure as configure_detour
                    pilot.reference=lambda anchor,t: survey.approach_reference(anchor,min(t,47.))
                    if (path.parent/'detour-prescan').exists():
                        pilot.reference=survey.prescan_reference
                        pilot.TASK_SECONDS+=survey.PRESCAN_S
                    return pilot.main(setup_position=lambda node: configure_detour(node,path.parent.parent))
                if guarded in ('quick', 'pier', 'approach', 'area', 'crate', 'perimeter', 'pipe-return'):
                    pilot.reference = {'approach': survey.approach_reference, 'quick': survey.quick_reference, 'pier': survey.area_reference, 'area': survey.area_reference,
                                       'crate': survey.crate_reference,
                                       'perimeter': survey.perimeter_reference,
                                       'pipe-return': survey.pipe_return_reference}[guarded]
                    return pilot.main()
                return pilot.main(setup_position=lambda node: configure(node, survey.corridor))
        guard_run = os.environ.get('STAGE3_PILLAR_GUARD_RUN')
        if guard_run:
            from pillar_guard_control import configure
            return pilot.main(setup_position=lambda node: configure(node, guard_run, ring_corridor))
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
