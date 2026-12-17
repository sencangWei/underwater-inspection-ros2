"""Reuse the guarded B0 box path with a deadline covering the full survey."""

import os
from pathlib import Path
import sys
from types import ModuleType

import contour_multiview_reference as survey
from contour_survey_reference import PHASE2

RECOVERY_DEADLINE_S = 75


def survey_pilot_source(source, recovery_deadline=RECOVERY_DEADLINE_S, *, settle_y=False):
    deadline = 'self.tick-self.started>45*NS'
    if source.count(deadline)!=1 or recovery_deadline<=survey.TASK_SECONDS:
        raise ValueError('unexpected frozen pilot recovery boundary')
    source = source.replace(deadline,f'self.tick-self.started>{recovery_deadline}*NS')
    if settle_y:
        target = 'target=reference(self.anchor,elapsed)'
        if source.count(target)!=1:
            raise ValueError('unexpected frozen pilot target call site')
        source = source.replace(target,'target=self.settled_reference(self.anchor,elapsed,sample)')
    return source


if __name__=='__main__':
    # Keep contact, odometry freshness, the two-second limit per loss, and
    # the task-local reference. Only the isolated task-wide deadline moves.
    source = Path(os.environ['STAGE3_LIVE_FROZEN_PILOT']).resolve()
    if source.name!='pilot.py' or source.read_bytes()!=(PHASE2/'pilot.py').read_bytes():
        raise ValueError('expected the frozen comparison pilot snapshot')
    pilot=ModuleType('pilot')
    pilot.__file__=str(source)
    route=None
    settled_reference=None
    if os.environ.get('STAGE3_LIVE_WIDE_SURVEY')=='1':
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
    exec(compile(survey_pilot_source(source.read_text(),deadline,settle_y=settled_reference is not None),
                 str(source),'exec'),pilot.__dict__)
    if settled_reference is not None:
        pilot.Pilot.settled_reference=settled_reference
    sys.modules['pilot']=pilot
    raise SystemExit(survey.main(setup_position=setup_position))
