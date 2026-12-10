"""A short handoff from an established path to its current painted divider."""
from typing import NamedTuple

import numpy as np

from .geometry import smooth_boundary
from .handoff import relative_to_path


class ExitWitness(NamedTuple):
    stamp: int
    epoch: int
    identities: tuple
    path: np.ndarray
    edges: dict
    blend_distance: float


def measured_divider(candidate, edge, projector, camera, mask, tolerance):
    """Require a continuous arc of current mask hits on the local fitted stripe."""
    if mask is None:
        return False
    pixels = np.asarray(candidate.get('knots', ()))
    if len(pixels) < 4:
        return False
    points, valid = projector.project(pixels, camera)
    xy = np.rint(pixels).astype(int)
    u, v = xy.T
    valid &= (u >= 0) & (v >= 0) & (u < mask.shape[1]) & (v < mask.shape[0])
    valid[valid] &= mask[v[valid], u[valid]] != 0
    supported, offset = relative_to_path(points, edge)
    valid &= supported & (np.abs(offset) <= tolerance)
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    contiguous = valid[1:] & valid[:-1] & (steps <= tolerance)
    indices = np.flatnonzero(contiguous)
    for run in np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1):
        if len(run) >= 3 and steps[run].sum() >= .30:
            return True
    return False


def matches_paint(current, previous, tolerance):
    inside, distances = relative_to_path(current, previous)
    common = current[inside]
    return (len(common) >= 4 and np.linalg.norm(common[-1] - common[0]) >= .45
            and (common[-1] - common[0]) @ (previous[-1] - previous[0]) > 0
            and np.percentile(np.abs(distances[inside]), 90) <= tolerance)


def blend_observed_paths(reference, current, travel, span, reach):
    """Morph only overlapping stations, anchored at the same recent driving target."""
    arcs = []
    for path in (reference, current):
        lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
        if len(lengths) < 2 or np.any(lengths < 1e-5) or np.any(np.diff(path[:, 0]) <= 0):
            raise ValueError('EXIT_UNSUPPORTED_ARC')
        arcs.append(np.r_[0., np.cumsum(lengths)])
    if ((reference[-1]-reference[0]) @ (current[-1]-current[0]) <
            np.cos(np.deg2rad(25))*np.linalg.norm(reference[-1]-reference[0])*np.linalg.norm(current[-1]-current[0])):
        raise ValueError('EXIT_HEADING_CONFLICT')
    length = min(a[-1] for a in arcs)
    if length < .30:
        raise ValueError('EXIT_UNSUPPORTED_ARC')
    stations = np.linspace(0., length, 1 + int(np.ceil(length/.06)))
    near, far = [np.column_stack([np.interp(stations, arc, path[:, axis]) for axis in (0, 1)])
                 for path, arc in zip((reference, current), arcs)]
    # One weight for the entire observed arc keeps the interpolated tangent
    # between the original tangents, even if the two centers are far apart.
    progress = np.clip(travel / span, 0., 1.)
    weight = progress**2 * (3 - 2*progress)
    path = near + weight*(far-near)
    end = next((i for i,p in enumerate(path) if np.linalg.norm(p)>reach), len(path))
    path = path[:end]
    if len(path)<4 or np.any(np.diff(path[:, 0])<=0) or np.linalg.norm(path[-1]-path[0])<.30:
        raise ValueError('EXIT_UNSUPPORTED_ARC')
    return path


def observed_exit(tracker, result, stamp, camera, old, by, reason, separation):
    role = tracker.outer_side
    move = result.get('_field_motion')
    if (role == 'off' or not move or old.need_ego_pair or not old.widths
            or tracker.ids != old.ids or tracker.epoch != old.epoch):
        return None
    sides = old.ids
    divider = sides.get(role)
    opposite = sides.get('right' if role == 'left' else 'left')
    outer = tracker.field_diagnostic.get('id')
    curves = result['_field_curves']
    if (tracker.field_diagnostic.get('state') != 'tracked'
            or tracker.field_diagnostic.get('adjacency') == 'ambiguous'
            or None in (divider, opposite, outer) or len({divider,opposite,outer}) != 3
            or divider not in curves or outer not in curves):
        return None
    sign = -1 if role == 'left' else 1
    width = tracker.site_width
    tolerance = tracker.site_radius
    witness = old.exit_witness
    if witness is None:
        if (reason not in ('WIDTH_CHANGED', 'NO_RELIABLE_SINGLE_BOUNDARY')
                or opposite not in curves or old.previous_path is None
                or old.last_choice not in ('single_left','single_right','dual')
                or not 0 < stamp-old.previous_path_stamp <= 150_000_000):
            return None
        # At transition onset, require a full neighboring lane OUTSIDE the
        # divider and the other ego edge one lane width INSIDE that divider.
        for a,b in ((divider,outer),(opposite,divider)):
            d = separation(curves[a],curves[b])
            if d is None or abs(d-sign*width) > tracker.cfg['width_change_max_m']+tolerance:
                return None
        source = old.previous_path_stamp
        saved = {}
        for key in (divider,opposite):
            if key not in old.observed or old.observed[key][0] != source:
                return None
            saved[key] = smooth_boundary(tracker.boundary(old.observed[key][1],camera))[0]
        # Measure the lateral correction at the previously accepted near
        # stations. The detection horizon is an upper bound, not the distance
        # over which every small correction must bias the new center.
        overlap, offsets = relative_to_path(old.previous_path, saved[divider])
        near_offsets = offsets[overlap][:4]
        if len(near_offsets) < 3 or np.any(sign*near_offsets <= 0):
            return None
        correction = abs(np.median(near_offsets) - sign*width/2)
        blend_distance = float(np.clip(correction, 2*tolerance, tracker.cfg['single_fit_arc_m']))
        witness = ExitWitness(source, old.epoch, (outer, divider, opposite), old.previous_path.copy(),
                              saved, blend_distance)
    source = witness.stamp
    if (witness.epoch != old.epoch or witness.identities != (outer, divider, opposite) or not 0 < stamp-source <= 1_500_000_000
            or old.exit_witness is not None and stamp-old.previous_path_stamp>150_000_000):
        return None
    for key, painted in witness.edges.items():
        if key not in curves and key == opposite:
            continue
        aligned = move(painted,source)
        if [k for k,c in curves.items() if matches_paint(c,aligned,tolerance)] != [key]:
            return None
    reach = tracker.cfg['single_observed_target_max_m']
    span = tracker.cfg['single_fit_arc_m']
    travel = np.linalg.norm(move([[0.,0.]],source)[0])
    if travel > span:
        return None
    reference = move(witness.path, source)
    ground = tracker.boundary(by[divider]['points'],camera)
    edge,tangent = smooth_boundary(tracker.single_boundary_window(ground,width))
    if not measured_divider(by[divider], edge, tracker.projector, camera, result.get('_field_mask'), tolerance):
        return None
    current = edge + sign*width/2*np.column_stack((-tangent[:,1],tangent[:,0]))
    path = blend_observed_paths(reference,current,travel,witness.blend_distance,reach)
    # The past path may supply the near station only while current paint
    # brackets it on the correct side. A third stripe inside the lane vetoes it.
    for key,curve in curves.items():
        valid, normal = relative_to_path(path,curve)
        if key == divider or key == opposite:
            side = sign if key == divider else -sign
            if ((key == divider or old.exit_witness is None) and valid.sum() < 4
                    or np.any(side*normal[valid] < width*.20)
                    or np.any(side*normal[valid] > width*.80)):
                return None
        elif np.any(np.abs(normal[valid]) < width/2-tolerance):
            return None
    quality = old.single_limit(stamp,path,by[divider],camera)
    return path,dict(observation_mode='mixed_exit_handoff', observed_id=divider, lane_width_m=width,
                     _exit_witness=witness,
                     width_updated=False,selection='observed_exit_handoff',
                     width_age_s=(stamp-old.last_dual)*1e-9,
                     single_distance_bound_m=old.single_travel_bound,
                     reliable_forward_end_m=float(path[-1,0]),**quality)
