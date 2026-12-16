"""B0 bench prefix that keeps the first wall in view during A→B transfer."""
from math import atan2, cos, degrees, pi, radians, sin

from live_opti_acoustic_box_loop import in_anchor_frame
from live_opti_acoustic_entry_overlap import _blend, _scan, RETURN_END_S, TASK_SECONDS
from live_opti_acoustic_entry_corner_anchor import (
    DITHER_DEG, SEED_YAW, STATION_A, STATION_B, X_PATCH, Y_PATCH,
    install_seed_heading, nominal_anchor, within_corridor,
)
from live_opti_acoustic_two_face_revisit import reference as original_reference


PASSES = {'x_reference': (1., 7.), 'y_reference': (9., 13.),
          'x_transfer': (15., 20.), 'x_station': (20., 25.),
          'y_query': (27., 31.)}
TRANSFER_START_S, TRANSFER_END_S = PASSES['x_transfer']
X_HOLD_SCAN_S = (25., 30., 35., 40., 45.)
LOCKED_Y_PATCH = (2.10, -2.05)
MID_Y_PATCH = (2.00, -2.05)
Y_SWEEPS = 3
Y_SWEEP_DEG = 2.
SETTLE_HOLD_S = 4.
SETTLE_MIN_NS = 750_000_000
SETTLE_MAX_AGE_NS = 200_000_000
SETTLE_MAX_GAP_NS = 250_000_000
SETTLE_MAX_ERROR_DEG = 1.
SETTLE_MAX_RATE_DEG_S = 1.
NS = 1_000_000_000
Y_KEYS = ('y_reference','y_query')
Y_DWELLS = {key:(PASSES[key][0]+i*SETTLE_HOLD_S, PASSES[key][0]+(i+1)*SETTLE_HOLD_S)
            for i,key in enumerate(Y_KEYS)}
SETTLED_PASSES = {
    k:(a+sum(PASSES[y][0]<=a for y in Y_KEYS)*SETTLE_HOLD_S,
       b+sum(PASSES[y][0]<b for y in Y_KEYS)*SETTLE_HOLD_S)
    for k,(a,b) in PASSES.items()}
SETTLED_TASK_SECONDS = TASK_SECONDS+len(Y_DWELLS)*SETTLE_HOLD_S
SETTLE_SPEC = dict(dwell_active_s=Y_DWELLS, minimum_source_duration_ns=SETTLE_MIN_NS,
                   maximum_pose_age_ns=SETTLE_MAX_AGE_NS, maximum_pose_gap_ns=SETTLE_MAX_GAP_NS,
                   maximum_heading_error_deg=SETTLE_MAX_ERROR_DEG,
                   maximum_heading_rate_deg_s=SETTLE_MAX_RATE_DEG_S)
FIRST_READY_SPEC = dict(SETTLE_SPEC, decision='first_received', sweep_duration_s=4.,
                        hold_until_active_s={key:SETTLED_PASSES[key][1] for key in Y_KEYS})
SLOW_SETTLE_SPEC = dict(SETTLE_SPEC,dwell_active_s={'y_reference':(9.,13.),'y_query':(36.,43.)})
SLOW_Y_SPEC = dict(SLOW_SETTLE_SPEC,decision='first_received',sweep_duration_s=9.,
                   hold_until_active_s={'y_reference':22.,'y_query':52.})
SLOW_Y_PASSES = {'x_reference':(1.,7.), 'y_reference':(13.,22.),
                 'x_transfer':(24.,29.), 'x_station':(29.,34.), 'y_query':(43.,52.)}
SLOW_Y_TASK_SECONDS = 70.


def _yaw_offset(pose, angle):
    shifted = pose.copy()
    shifted[3] += angle
    return shifted


def _repeat_y(pose, elapsed, start, stop):
    # Each monotonic sweep is a complete traversal with zero rate at reversals.
    fraction = (elapsed-start)/(stop-start)
    return _yaw_offset(pose, -radians(Y_SWEEP_DEG)*cos(pi*Y_SWEEPS*fraction))


def reference(anchor, elapsed, *, query_y_patch=Y_PATCH, repeat_y=False, skipped_y=()):
    t = max(0., elapsed)
    datum = nominal_anchor(anchor)

    def view(position, patch):
        x, y = position
        return in_anchor_frame(datum, (x, y, 0., atan2(patch[1]-y, patch[0]-x)))

    ax, ay, bx, by = (view(position, patch) for position, patch in
                      ((STATION_A, X_PATCH), (STATION_A, Y_PATCH),
                       (STATION_B, X_PATCH), (STATION_B, query_y_patch)))
    x_lo, x_hi = PASSES['x_reference']
    y_lo, y_hi = PASSES['y_reference']
    b_lo, b_hi = PASSES['x_station']
    q_lo, q_hi = PASSES['y_query']
    yaw_delta = radians(Y_SWEEP_DEG) if repeat_y else 0.
    if t <= x_hi:
        return _scan(ax, t, x_lo, x_hi, DITHER_DEG)
    if t < y_lo:
        return _blend(ax, _yaw_offset(ay,-yaw_delta), (t-x_hi)/(y_lo-x_hi))
    if t <= y_hi:
        if repeat_y:
            if 'y_reference' in skipped_y:
                return _yaw_offset(ay,-yaw_delta)
            return _repeat_y(ay,t,y_lo,y_hi)
        return _scan(ay, t, y_lo, y_hi, DITHER_DEG)
    if t < TRANSFER_START_S:
        return _blend(_yaw_offset(ay,-yaw_delta if 'y_reference' in skipped_y else yaw_delta),
                      ax, (t-y_hi)/(TRANSFER_START_S-y_hi))
    if t <= TRANSFER_END_S:
        pose = _blend(ax, bx, (t-TRANSFER_START_S)/(TRANSFER_END_S-TRANSFER_START_S))
        return _scan(pose, t, TRANSFER_START_S, TRANSFER_END_S, DITHER_DEG)
    if t <= b_hi:
        return _scan(bx, t, b_lo, b_hi, DITHER_DEG)
    if t < q_lo:
        return _blend(bx, _yaw_offset(by,-yaw_delta), (t-b_hi)/(q_lo-b_hi))
    if t <= q_hi:
        if repeat_y:
            if 'y_query' in skipped_y:
                return _yaw_offset(by,-yaw_delta)
            return _repeat_y(by,t,q_lo,q_hi)
        return _scan(by, t, q_lo, q_hi, DITHER_DEG)
    terminal = original_reference(datum, TASK_SECONDS)
    if t < RETURN_END_S:
        return _blend(_yaw_offset(by,-yaw_delta if 'y_query' in skipped_y else yaw_delta),
                      terminal, (t-q_hi)/(RETURN_END_S-q_hi))
    return terminal


def reference_y_lock(anchor, elapsed):
    return reference(anchor, elapsed, query_y_patch=LOCKED_Y_PATCH)


def reference_x_hold(anchor, elapsed):
    """Screen co-visibility at station B before attempting a moving return."""
    first = X_HOLD_SCAN_S[0]
    if elapsed <= first:
        return reference(anchor, elapsed)
    pose = reference(anchor, first)
    for start, stop in zip(X_HOLD_SCAN_S, X_HOLD_SCAN_S[1:]):
        if elapsed <= stop:
            return _scan(pose, elapsed, start, stop, DITHER_DEG)
    return pose


def reference_y_mid(anchor, elapsed):
    return reference(anchor, elapsed, query_y_patch=MID_Y_PATCH)


def reference_y_repeat(anchor, elapsed):
    return reference(anchor, elapsed, query_y_patch=MID_Y_PATCH, repeat_y=True)


def settled_route_age(elapsed):
    return elapsed-sum(min(hi-lo,max(0.,elapsed-lo)) for lo,hi in Y_DWELLS.values())


def reference_y_settled(anchor, elapsed, skipped=()):
    return reference(anchor,settled_route_age(elapsed),query_y_patch=MID_Y_PATCH,
                     repeat_y=True,skipped_y=skipped)


def first_ready_route_age(elapsed,profile):
    added = 0.
    for key,(lo,_) in profile['dwell_active_s'].items():
        a,b = PASSES[key]
        extra = profile['hold_until_active_s'][key]-lo-(b-a)
        added += min(extra,max(0.,elapsed-lo))
    return elapsed-added


def reference_y_first_ready(anchor, elapsed, started, *, profile=FIRST_READY_SPEC):
    for key,(lo,_) in profile['dwell_active_s'].items():
        if lo<=elapsed<=profile['hold_until_active_s'][key]:
            entry = reference_y_repeat(anchor,PASSES[key][0])
            if key not in started:
                return entry
            begin = started[key]
            span = profile['sweep_duration_s']
            return _repeat_y(_yaw_offset(entry,radians(Y_SWEEP_DEG)),
                             min(elapsed,begin+span),begin,begin+span)
    return reference(anchor,first_ready_route_age(elapsed,profile),query_y_patch=MID_Y_PATCH,repeat_y=True,
                     skipped_y=tuple(key for key in Y_KEYS if key not in started))


def wrap_degrees(angle_rad):
    return degrees(atan2(sin(angle_rad),cos(angle_rad)))


class YSettle:
    """Admit a scan using distinct fresh yaw samples within a capped dwell."""

    def __init__(self, *, first_ready=False, profile=FIRST_READY_SPEC):
        self.first_ready = first_ready
        self.profile = profile
        self.samples = {key:[] for key in Y_KEYS}
        self.approved = {}
        self.started = {}
        self.resets = {key:{} for key in Y_KEYS}
        self.was_paused = False
        self.resume_source_ns = None

    def clear(self,key,reason):
        samples = self.samples[key]
        if samples and self.first_ready:
            counts = self.resets[key]
            counts[reason] = counts.get(reason,0)+1
        samples.clear()

    def update(self,anchor,elapsed,tick,sample,paused):
        decisions = []
        if self.first_ready:
            if self.was_paused and not paused:
                self.resume_source_ns = tick
            self.was_paused = paused
        for key,(lo,hi) in self.profile['dwell_active_s'].items():
            if elapsed<lo or key in self.approved:
                continue
            need = reference_y_repeat(anchor,PASSES[key][0])[3]
            samples = self.samples[key]
            age = tick-sample[2] if sample is not None else None
            pose_active_s = elapsed-age/NS if age is not None else None
            if paused:
                self.clear(key,'pause')
            elif age is None or not 0<=age<=SETTLE_MAX_AGE_NS:
                self.clear(key,'missing_or_stale')
            elif self.first_ready and self.resume_source_ns is not None and sample[2]<self.resume_source_ns:
                self.clear(key,'before_resume')
            elif pose_active_s<lo:
                self.clear(key,'before_dwell')
            elif pose_active_s<hi:
                pose,_,source = sample
                yaw = float(pose[5])
                error = wrap_degrees(yaw-need)
                if abs(error)>SETTLE_MAX_ERROR_DEG:
                    self.clear(key,'yaw_error')
                elif not samples or source>samples[-1]['source_ns']:
                    if samples:
                        gap = source-samples[-1]['source_ns']
                        delta = abs(wrap_degrees(yaw-samples[-1]['yaw_rad']))
                        if gap>SETTLE_MAX_GAP_NS:
                            self.clear(key,'pose_gap')
                        elif delta*NS>SETTLE_MAX_RATE_DEG_S*gap:
                            self.clear(key,'yaw_rate')
                    observation = dict(source_ns=source,yaw_rad=yaw,error_deg=error)
                    if self.first_ready:
                        observation['observed_source_ns'] = tick
                    samples.append(observation)
            duration = samples[-1]['source_ns']-samples[0]['source_ns'] if samples else 0
            newest_age = tick-samples[-1]['source_ns'] if samples else None
            allowed = (bool(samples) and duration>=SETTLE_MIN_NS
                       and 0<=newest_age<=SETTLE_MAX_AGE_NS and not paused)
            if self.first_ready:
                allowed = allowed and elapsed<=hi
            if elapsed>=hi or (self.first_ready and allowed):
                self.approved[key] = allowed
                decision = dict(window=key,approved=allowed,source_duration_ns=duration,
                                active_s=elapsed,target_yaw_rad=float(need),samples=list(samples))
                if self.first_ready:
                    if allowed:
                        self.started[key] = elapsed
                    decision.update(sweep_start_active_s=elapsed if allowed else None,
                                    sweep_start_source_ns=tick if allowed else None,
                                    resume_source_ns=self.resume_source_ns,
                                    resets=dict(self.resets[key]))
                decisions.append(decision)
        if self.first_ready:
            return reference_y_first_ready(anchor,elapsed,self.started,profile=self.profile),decisions
        skipped = [key for key,ok in self.approved.items() if not ok]
        return reference_y_settled(anchor,elapsed,skipped),decisions


def settled_pilot_reference(self,anchor,elapsed,sample,*,first_ready=False,profile=FIRST_READY_SPEC):
    if not hasattr(self,'y_settle_gate'):
        self.y_settle_gate = YSettle(first_ready=first_ready,profile=profile)
    target,decisions = self.y_settle_gate.update(anchor,elapsed,self.tick,sample,self.loss)
    for decision in decisions:
        self.report('y_settle_decision',**decision)
    return target


def first_ready_pilot_reference(self,anchor,elapsed,sample):
    return settled_pilot_reference(self,anchor,elapsed,sample,first_ready=True)


def slow_y_pilot_reference(self,anchor,elapsed,sample):
    return settled_pilot_reference(self,anchor,elapsed,sample,first_ready=True,profile=SLOW_Y_SPEC)
