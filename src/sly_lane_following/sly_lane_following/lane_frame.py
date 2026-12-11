"""Control-relevant fields travel as a single message keyed by camera exposure."""
import math

import numpy as np

from .geometry import VisualPurePursuit
from .control import inside_entry_band
from .footprint import BODY_HALF_M, FRONT_X_M

GROUND_FRAME = 'sly_rear_axle_ground'


def current_paint_spans(candidates, roles, projector, camera, mask, step):
    """Rear-frame x intervals between adjacent accepted knots on current mask pixels."""
    spans = {}
    height, width = mask.shape
    for candidate in candidates:
        side = roles.get(candidate['id'])
        if side is None:
            continue
        points = np.asarray(candidate.get('knots', []), dtype=float)
        if len(points) < 2:
            continue
        xy = np.rint(points).astype(int)
        x, y = xy.T
        inside = (x >= 0) & (y >= 0) & (x < width) & (y < height)
        support = np.zeros(len(x), dtype=bool)
        support[inside] = mask[y[inside], x[inside]] != 0
        ground, valid = projector.project(points, camera)
        axis = 0 if candidate.get('scan_axis') == 'column' else 1
        support &= valid
        adjacent = support[:-1] & support[1:] & (abs(np.diff(points[:,axis])) <= step+1e-3)
        samples = np.flatnonzero(adjacent)
        intervals = []
        for run in np.split(samples, np.flatnonzero(np.diff(samples)>1)+1):
            if len(run):
                observed_x = ground[run[0]:run[-1]+2, 0]
                intervals.append([float(min(observed_x)), float(max(observed_x))])
        if intervals:
            spans[side] = intervals
    return spans


def path_frame(stamp_ns, image_frame, result, epoch):
    control = result.get('control', {})
    metric = control.get('metric_reason', result['reason'])
    valid = bool(control.get('metric_valid', False))
    points = control['metric_path'] if valid else []
    forward = [point[0] for point in points]
    mode = control.get('observation_mode', 'invalid')
    source = 'cached' if mode == 'predicted_cached_path' else 'current' if valid else 'none'
    return dict(stamp_ns=stamp_ns, frame_id=GROUND_FRAME, image_frame=image_frame,
                valid=valid, path=points, state='PATH' if valid else 'NO_PATH',
                source=source, path_extent_x_m=[min(forward),max(forward)] if forward else [],
                observed_paint_x_m=result.get('observed_paint_x_m', {}) if source == 'current' else {},
                reliable_forward_end_m=control.get('reliable_forward_end_m') if source == 'current' else None,
                vision=result['reason'], metric=metric,
                mode=mode, epoch=epoch)


def observed_curve(frame, control, cfg):
    """Check the commanded rear-axle arc against a near, paint-supported bend."""
    sides = frame.get('curve_entry_sides')
    if (not control['valid'] or 'field_width_m' not in cfg or frame.get('source') != 'current'
            or not sides or frame.get('mode') not in ('dual', 'mixed_near_left', 'mixed_near_right',
                                                      'single_left', 'single_right')):
        return False
    spans = frame.get('observed_paint_x_m', {})
    if not all(any(hi-lo >= .30 and lo <= cfg['single_observed_target_max_m'] for lo,hi in spans.get(side, ()))
               for side in sides):
        return False
    path = np.asarray(control['metric_path'])
    points = path[np.linalg.norm(path, axis=1) <= cfg['single_observed_target_max_m']]
    if len(points) < 3 or np.any(np.diff(points[:, 0]) <= 0):
        return False
    # Inspect the first continuous metre, including its direction. This
    # rejects straight, parallel neighbors even when a PP target exists.
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if arc[-1] < .6:
        return False
    stations = np.linspace(0, min(1., arc[-1]), 5)
    x,y = [np.interp(stations, arc, axis) for axis in points.T]
    k = control['curvature_request']
    turn = math.atan(cfg['wheelbase']*k)
    if abs(turn) > cfg['max_steering'] or x[0] <= 0:
        return False
    # Fit the tangent over a continuous observed metre. Bound the departure
    # from the fit by deducting it from both available lateral margins.
    center = np.column_stack((x, y))
    tangent = center[-1]-center[0]
    tangent /= np.linalg.norm(tangent)
    normal = np.array([-tangent[1], tangent[0]])
    half = cfg['field_width_m']/2-cfg['field_width_radius_m']
    half -= np.max(np.abs((center-center[0]) @ normal))
    if half <= BODY_HALF_M:
        return False
    return center,tangent,normal,half,turn


def reachable_field_curve(frame, control, cfg, entry_speed):
    section = observed_curve(frame, control, cfg)
    return bool(section and feasible_entry(*section, entry_speed, cfg))


def entry_bands(section, cfg):
    """Angles at rest whose constant-curvature sweep fits the measured bend."""
    center,tangent,normal,half,_ = section
    limit = cfg['max_steering']
    angles = np.linspace(-limit, limit, 141)
    distance = np.arange(.05, 2 * cfg['single_observed_target_max_m'], .10)
    curvature = np.tan(angles)[:, None] / cfg['wheelbase']
    heading = curvature * distance
    # sinc is well conditioned for the straight-wheel candidate as well.
    x = distance * np.sinc(heading/np.pi)
    y = distance * np.sin(heading/2) * np.sinc(heading/(2*np.pi))
    ok = swept_fits(center, tangent, normal, half, x, y, np.cos(heading), np.sin(heading))
    keep = np.flatnonzero(ok)
    runs = np.split(keep, np.flatnonzero(np.diff(keep) > 1) + 1)
    return [[float(angles[r[0]]), float(angles[r[-1]])] for r in runs if len(r) >= 3]


def feasible_entry(center,tangent,normal,half,turn,speed,cfg):
    """Intersect swept bicycle footprints with the ends of the observed road section."""
    if (cfg['max_steering'] + abs(turn))*speed > cfg['steering_rate']*center[0,0]:
        return False
    ds = .10
    distance = np.arange(ds/2, 2*cfg['single_observed_target_max_m'], ds)
    # Follow the first command, then test reachable terminal steering angles
    # as the bend tightens. Bound both front- and shaft-angle slew.
    rate = min(cfg['steering_rate'],cfg.get('steering_wheel_rate',4.)/21.775)
    ramp = rate/max(speed,.1)
    angles = np.linspace(0.,math.copysign(cfg['max_steering'],tangent[1]),17)
    starts = np.repeat(np.linspace(0.,center[0,0],5),len(angles))[:,None]
    ends = np.tile(angles,5)[:,None]
    first = np.clip(turn,-ramp*distance,ramp*distance)
    switch = np.clip(turn,-ramp*starts,ramp*starts)
    room = ramp*np.maximum(0.,distance-starts)
    steering = np.where(distance<starts,first,switch+np.clip(ends-switch,-room,room))
    dh = ds*np.tan(steering)/cfg['wheelbase']
    heading = np.cumsum(dh,axis=1)-dh/2
    x = np.cumsum(ds*np.cos(heading),axis=1)
    y = np.cumsum(ds*np.sin(heading),axis=1)
    c,s = np.cos(heading+dh/2),np.sin(heading+dh/2)
    return bool(swept_fits(center,tangent,normal,half,x,y,c,s).any())


def swept_fits(center,tangent,normal,half,x,y,c,s):
    ok = np.ones(len(x),dtype=bool)
    row = np.arange(len(x))
    for longitudinal in (0., FRONT_X_M):
        for lateral in (-BODY_HALF_M,BODY_HALF_M):
            px = x+longitudinal*c-lateral*s
            py = y+longitudinal*s+lateral*c
            along = px*tangent[0]+py*tangent[1]
            for point in (center[0],center[-1]):
                station = point@tangent
                i = np.argmax(along>=station,axis=1)
                j = np.maximum(0,i-1)
                span = along[row,i]-along[row,j]
                fraction = (station-along[row,j])/np.maximum(span,1e-9)
                cross = ((px[row,j]+fraction*(px[row,i]-px[row,j])-point[0])*normal[0] +
                         (py[row,j]+fraction*(py[row,i]-py[row,j])-point[1])*normal[1])
                ok &= (i>0) & (span>0) & (np.abs(cross)<=half)
                if longitudinal==0.:
                    ok &= c[row,i]*tangent[0]+s[row,i]*tangent[1] >= math.cos(math.radians(18))
    return ok


def choose_entry_angle(bands, actual):
    band = min(bands, key=lambda b: max(0., b[0]-actual, actual-b[1]))
    lo, hi = band
    margin = min(math.radians(1.), (hi-lo)/2)
    target = actual if inside_entry_band(actual, band) else max(lo+margin, min(hi-margin, actual))
    return band, target


def target_tangent(path, target):
    points = np.asarray(path, dtype=float)
    i = int(np.argmin(np.linalg.norm(points-target, axis=1)))
    delta = points[min(i+1, len(points)-1)] - points[max(i-1,0)]
    return delta / max(1e-9, np.linalg.norm(delta))


class PathFollower:
    """Independent state for steering smoothing, reset on source/clock discontinuity."""
    def __init__(self, config):
        self.servo = VisualPurePursuit(dict(config, allow_single_boundary=False))
        self.last_epoch = None
        self.last_good = None
        self.gap = False

    def follow(self, frame, now_ns, timeout_s=.5, measured_front=None):
        stamp = frame['stamp_ns']
        if type(stamp) is not int or type(frame['valid']) is not bool:
            raise ValueError('INVALID_PATH_FRAME')
        age = (now_ns - stamp) * 1e-9
        reason = frame['metric']
        if frame['epoch'] != self.last_epoch:
            self.servo.reset()
            self.last_epoch = frame['epoch']
        if frame['frame_id'] != GROUND_FRAME:
            reason = 'PATH_FRAME_MISMATCH'
        elif not -.05 <= age <= timeout_s:
            reason = 'STALE_IMAGE_HEADER'
        valid = frame['valid'] and reason == 'MODEL_GROUND_PROJECTION'
        path = dict(valid=valid, metric_valid=valid, reason=reason, metric_reason=reason,
                    metric_path=frame['path'] if valid else [], observation_mode=frame['mode'])
        if self.gap and valid and self.last_good is not None:
            old_stamp, old_epoch, old_angle, old_target, old_tangent = self.last_good
            new_points = np.asarray(frame['path'])
            nearby = (len(new_points) >= 2 and new_points.ndim == 2 and new_points.shape[1] == 2
                      and np.linalg.norm(new_points-old_target, axis=1).min() < .35
                      and target_tangent(new_points, old_target) @ old_tangent >= .9)
            if nearby and old_epoch == frame['epoch'] and 0 < stamp-old_stamp <= min(timeout_s,.15)*1e9:
                self.servo.steering = old_angle if measured_front is None else measured_front
                self.servo.last_stamp = old_stamp
        control = self.servo.track_metric(path, stamp)
        self.gap = not control['valid']
        if control['valid']:
            target = np.asarray(control['target_rear_m'])
            self.last_good = (stamp, frame['epoch'], control['steering_angle'], target,
                              target_tangent(control['metric_path'], target))
        elif reason in ('PATH_FRAME_MISMATCH', 'STALE_IMAGE_HEADER') or frame.get('epoch') is None:
            self.last_good = None
        speed = control['speed']
        if frame['mode'] in ('predicted_cached_path','field_turn_reference'):
            speed = min(speed, .1)
        if not math.isfinite(speed) or not math.isfinite(control['steering_angle']):
            raise ValueError('INVALID_LANE_COMMAND')
        cfg = self.servo.cfg
        section = observed_curve(frame, control, cfg)
        bands = entry_bands(section, cfg) if section else []
        cruise_entry = bool(section and feasible_entry(*section, speed, cfg))
        crawl = self.servo.cfg.get('curve_entry_crawl_mps', .2)
        crawl_entry = (not cruise_entry and speed > crawl and
                       section and feasible_entry(*section, crawl, cfg))
        target = choose_entry_angle(bands, measured_front)[1] if bands and measured_front is not None else None
        return dict(frame, entry_front_bands=bands, entry_target_rad=target, curve_entry_verified=bool(cruise_entry or crawl_entry),
                    curve_entry_reason=('可判断接入' if bands else '当前支撑无法验证接入' if section else
                                        '白线支撑太短' if frame.get('curve_entry_sides') else '边界身份未确认'),
                    curve_entry_crawl_mps=crawl if crawl_entry else None,
                    valid=control['valid'], metric=control['metric_reason'],
                    state='TRACKING' if control['valid'] else 'WAIT_LANE',
                    speed=float(speed), steering_angle=control['steering_angle'],
                    target_rear_m=control.get('target_rear_m'), path=control['metric_path'])
