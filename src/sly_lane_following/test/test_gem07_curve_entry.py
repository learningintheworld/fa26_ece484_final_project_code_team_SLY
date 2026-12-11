"""Field-entry regressions for fresh paint, vehicle reach, and finite authority."""
from types import SimpleNamespace

import numpy as np
import pytest

from sly_lane_following.gem07_mission import Gem07Mission, ObservedLane
from sly_lane_following.lane_frame import reachable_field_curve


def curve_inputs():
    x = np.linspace(3.8, 6., 31)
    y = -.06*x*x
    frame = dict(source='current', mode='single_right', curve_entry_sides=['right'],
                 observed_paint_x_m={'right': [[3.8, 6.]]})
    cfg = dict(field_width_m=3.5301, field_width_radius_m=.175, single_observed_target_max_m=7.,
               wheelbase=2.565, max_steering=np.deg2rad(35), steering_rate=.6)
    control = dict(valid=True, metric_path=np.column_stack([x, y]), curvature_request=-.11)
    return frame, control, cfg


def test_entry_requires_current_signed_support_and_reachable_corridor():
    frame, control, cfg = curve_inputs()
    assert reachable_field_curve(frame, control, cfg, .2)
    assert not reachable_field_curve(dict(frame, source='cached'), control, cfg, .2)
    assert not reachable_field_curve(dict(frame, curve_entry_sides=['left']), control, cfg, .2)
    assert not reachable_field_curve(frame, dict(control, curvature_request=-.7), cfg, .2)
    shifted = control['metric_path'] + [0., 4.]
    assert not reachable_field_curve(frame, dict(control, metric_path=shifted), cfg, .2)


def test_registered_prefix_expires_and_needs_stopping_room():
    lane = ObservedLane(10., .1, .1, '', 'MODEL_GROUND_PROJECTION', 'field_turn_reference',
                        ((4., 0.), (6., 0.)), 'ego:1')
    m = SimpleNamespace(lane=lane, recovery_epoch=lane.epoch, front=1.835, rear=1.2904, speed=.1)
    motion = SimpleNamespace(samples=[(10., .15, 0., None)])
    lane.reference_stamp_ns = 9_000_000_000
    assert not Gem07Mission.prefix_has_room(m, 10.05, motion)
    lane.registered_prefix = True
    assert Gem07Mission.prefix_has_room(m, 10.05, motion)
    assert not Gem07Mission.prefix_has_room(m, 10.2, motion)
    m.speed = 2.
    assert not Gem07Mission.prefix_has_room(m, 10.05, motion)
    m.speed = .1
    assert not Gem07Mission.prefix_has_room(m, 10.05, SimpleNamespace(samples=[]))
