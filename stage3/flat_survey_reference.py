"""Fixed-depth, estimate-fed B0 mapping prefix, then hand off to live guidance."""

from math import cos, pi, sin
import json
import os
from pathlib import Path
import sys

import numpy as np

import contour_multiview_reference as pilot
from side_pillar_survey_reference import KNOTS as SIDE_PILLAR_KNOTS


FLAT_SECONDS = 91.
ROLLING_START_SETTLE_S = 1.2
WEAK_DEMO_START_SETTLE_S = 3.2
FLAT_GOAL_NE = (4.90, 1.02)
FLAT_HANDOFF_NE = (1.70, .08)
FLAT_KNOTS = np.vstack((SIDE_PILLAR_KNOTS[:3], (
    (36., 3.15, 1.80, 0., -.32),
    (43., 3.48, 1.78, 0., -.38),
    (47., 3.48, 1.78, 0., -.38),
    (61., 1.72, 1.55, 0., .09),
    (81., *FLAT_HANDOFF_NE, 0., .15),
    (FLAT_SECONDS, *FLAT_HANDOFF_NE, 0., .15),
)))


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., FLAT_SECONDS))
    i = int(np.clip(np.searchsorted(FLAT_KNOTS[:,0], t, side='right')-1, 0, len(FLAT_KNOTS)-2))
    a, b = FLAT_KNOTS[i:i+2]
    s = .5-.5*cos(pi*(t-a[0])/(b[0]-a[0]))
    x, y, _, yaw = a[1:]+s*(b[1:]-a[1:])
    c, d = cos(anchor[3]), sin(anchor[3])
    return np.array([anchor[0]+c*x-d*y, anchor[1]+d*x+c*y, anchor[2], anchor[3]+yaw])


def within_corridor(anchor, pose):
    dx, dy = np.asarray(pose[:2])-anchor[:2]
    c, d = cos(anchor[3]), sin(anchor[3])
    x, y = c*dx+d*dy, -d*dx+c*dy
    # Keep acquisition upstream of the main pillar and outside its east face.
    # World contacts are still checked independently by the layered pilot.
    east_min=-.55 if x<=2.25 else -.35
    return (-.35 <= x <= 3.66 and east_min <= y <= 2.15 and abs(pose[2]-anchor[2]) <= .30
            and (x <= 2.40 or y >= 1.35))


def main():
    if os.environ.get('STAGE3_FLAT_SURVEY') != '1':
        raise SystemExit('use the isolated B0 flat survey runner')
    try:
        map_age_ms = int(os.environ.get('STAGE3_FLAT_MAP_MAX_AGE_MS', '1500'))
        tracking_s = int(os.environ.get('STAGE3_FLAT_TRACK_SECS', '50'))
    except ValueError:
        raise SystemExit('flat map age and tracking window must be integers') from None
    rolling=os.environ.get('STAGE3_FLAT_SWEPT')=='1'
    known=os.environ.get('STAGE3_FLAT_KNOWN_FIXTURE')=='1'
    current=os.environ.get('STAGE3_FLAT_B1_CURRENT')=='1'
    weak_demo=os.environ.get('STAGE3_FLAT_B1_WEAK_DEMO')=='1'
    if current and not known:
        raise SystemExit('B1 constant-current control requires the isolated known fixture')
    if known:
        if not rolling:
            raise SystemExit('known fixture requires the isolated swept pilot')
        from flat_known_fixture import KNOWN_CONTACT
        pilot.qualified_pilot.CONTACTS=(*pilot.qualified_pilot.CONTACTS,KNOWN_CONTACT)
        if os.environ.get('STAGE3_FLAT_KNOWN_BACKDROP')=='1':
            from flat_known_fixture import KNOWN_BACKDROP_CONTACT
            pilot.qualified_pilot.CONTACTS=(*pilot.qualified_pilot.CONTACTS,KNOWN_BACKDROP_CONTACT)
    if not (1 <= map_age_ms <= 1500 and 5 <= tracking_s <= (135 if rolling else 90)):
        raise SystemExit('invalid isolated B0 map-age or tracking window')

    def configure(node):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'stage4'))
        from online_bay_tracking import attach_controller

        if known:
            if current:
                from b1_current_gate import attach_gate

                path=node.args.config/'b1-planar-trim.json'
                trim_args={}
                if path.is_file():
                    record=json.loads(path.read_text())
                    if (not isinstance(record,dict) or record.get('case')!='B1'
                            or not isinstance(record.get('trim_body_n'),list)):
                        raise ValueError('expected an explicit B1 body-frame trim snapshot')
                    trim_args['current_trim_body_n']=record['trim_body_n']
                attach_gate(node,allow_weak_demo=weak_demo)
                attach_controller(node,map_age_ms*1_000_000,timeout_s=tracking_s,
                                  fixed_depth=True,swept=True,known_fixture=True,constant_current=True,
                                  **trim_args)
            else:
                attach_controller(node,map_age_ms*1_000_000,timeout_s=tracking_s,
                                  fixed_depth=True,swept=True,known_fixture=True)
        elif rolling:
            attach_controller(node,map_age_ms*1_000_000,timeout_s=tracking_s,fixed_depth=True,swept=True)
        else:
            attach_controller(node,map_age_ms*1_000_000,timeout_s=tracking_s,fixed_depth=True)

    pilot.reference = (lambda anchor,_elapsed: anchor.copy()) if rolling else reference
    pilot.within_corridor = within_corridor
    pilot.TASK_SECONDS = ((WEAK_DEMO_START_SETTLE_S if weak_demo else ROLLING_START_SETTLE_S)
                          if rolling else FLAT_SECONDS)
    return pilot.main(setup_position=configure)


if __name__ == '__main__':
    raise SystemExit(main())
