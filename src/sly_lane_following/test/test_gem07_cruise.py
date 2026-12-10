"""Exercise selection, path validation and the real execution tick without a CAN bus."""
import json
import math
from pathlib import Path

import pytest

pytest.importorskip('pacmod2_msgs.msg')
from sly_lane_following.gem07_mission import CommandSelection, decode_auto_frame
from sly_lane_following.geometry import load_control_config
from sly_lane_following.lane_frame import PathFollower
from test_release_feedback_gem07 import Rig


def driving():
    rig = Rig()
    rig.e4_state='DRIVING'
    rig.mission.armed = rig.mission.handoff = True
    rig.mission.wait_lane_recovery = False
    rig.mission.terminal_limit = rig.cfg['max_speed']
    rig.mission.speed = .4
    rig.mission.state = 'LANE_TRACK'
    rig.brake = 0.
    return rig


def advance(rig, speed=.4):
    rig.ns += 50_000_000
    rig.feedback_time = rig.now()
    rig.report_times.update(dict.fromkeys(('global','gear','brake'),rig.now()))
    rig.cruise.observe_speed(rig.ns,speed,True)
    rig.speed = speed


@pytest.mark.parametrize('sign', [-1,1])
@pytest.mark.parametrize('keyboard', [False,True])
def test_path_or_key_to_pacmod_and_handback(sign,keyboard):
    rig=driving()
    config=load_control_config(Path(__file__).resolve().parents[1]/'config/e4_pure_pursuit.yaml')
    limit=rig.cfg['max_front_steering']
    assert limit==math.radians(35)
    follower=PathFollower(config)
    selection=CommandSelection(rig.cfg['max_speed'],limit,config['steering_rate'])
    rig.selection=selection
    frame=dict(frame_id='sly_rear_axle_ground',valid=True,metric='MODEL_GROUND_PROJECTION',
               vision='OK',mode='dual',epoch='test',image_frame='camera',source='current')
    keys=({'A'} if sign>0 else {'D'}) if keyboard else set()
    last=0.
    for i in range(165):
        advance(rig)
        frame.update(stamp_ns=rig.ns,path=[[1.,0.],[1.6,0.],[2.,sign*3.],[2.1,sign*5.]])
        if keyboard or i>=150:
            frame['path']=[[1.,0.],[3.,0.],[6.,0.]]
        auto=follower.follow(frame,rig.ns)
        lane=decode_auto_frame(json.dumps(auto),2.,limit)
        assert not lane.error()
        rig.mission.lane=lane
        v,angle=selection.select(rig.now(),rig.mission,(lane.speed,lane.steer),
                                 keys if i<150 else set(),False)
        rig.tick(v,angle)
        assert abs(angle-last)<=.6*.05+1e-9
        last=angle
        cmd=rig.sent['steering']
        assert cmd.angular_velocity_limit==4.
        if i==149:
            assert angle==pytest.approx(sign*limit,abs=1e-9)
            expected=math.radians(-.1084*35**2+21.775*35)
            assert cmd.angular_position==pytest.approx(sign*expected,abs=1e-8)
        if i==150:
            assert selection.source=='AUTO' and v>0


def test_sustained_overspeed_release_and_timeout():
    rig=driving()
    for _ in range(12):
        advance(rig,1.3)
        rig.tick(1.,0.)
    assert rig.sent['brake'].command==pytest.approx(.18)
    assert rig.sent['accel'].command==0.
    for _ in range(4):
        advance(rig,.7)
        rig.tick(1.,0.)
    assert rig.cruise.reason=='WAIT_CRUISE_BRAKE_RELEASE'
    stamp=rig.cruise.release_stamp
    rig.feedback(stamp,0.)
    assert rig.cruise.low_reports==0
    rig.feedback(stamp+1,0.)
    rig.feedback(stamp+1,0.)
    assert rig.cruise.low_reports==1
    rig.feedback(stamp+2,.04)
    assert rig.cruise.low_reports==0
    for _ in range(62):
        advance(rig,.7)
        rig.tick(1.,0.)
    assert not rig.gate.enabled and rig.gate.reason=='CRUISE_RELEASE_TIMEOUT'
    assert rig.sent['accel'].command==0. and rig.sent['brake'].command==.7


@pytest.mark.parametrize('action',['traffic','U','S','override'])
def test_priority_during_release(action):
    rig=driving()
    rig.cruise.require_release()
    advance(rig)
    rig.tick(1.,0.)
    assert rig.cruise.reason=='WAIT_CRUISE_BRAKE_RELEASE'
    advance(rig,.8)
    if action=='traffic':
        rig.mission.state='STOP_APPROACH'
        rig.mission.event_station=2.
        rig.tick(.1,0.)
    elif action=='override':
        rig.override=True
        rig.tick(1.,0.)
        assert not rig.sent['enable'] and rig.e4_state=='RELEASED'
        return
    else:
        if action=='U':
            rig.gate.disarm('OPERATOR_STOP')
        rig.tick(0.,0.)
    assert rig.sent['accel'].command==0. and rig.sent['brake'].command==.7


def test_positive_source_change_cannot_bypass_pending_release():
    rig=driving()
    advance(rig)
    rig.cruise.require_release()
    rig.tick(1.,0.)
    rig.mission.event_station=5.
    rig.mission.state='STOP_APPROACH'
    advance(rig)
    rig.tick(1.,0.)
    assert rig.sent['accel'].command == 0.
    for _ in range(2):
        advance(rig)
        rig.feedback(rig.ns, .01)
    rig.tick(1.,0.)
    assert rig.sent['accel'].command > 0.


def test_released_cruise_ramps_from_zero():
    rig=driving()
    rig.cruise.require_release()
    for _ in range(3):
        advance(rig)
        rig.tick(1.,0.)
        assert rig.sent['accel'].command == 0.
    for _ in range(2):
        advance(rig)
        rig.feedback(rig.ns,.01)
        rig.tick(1.,0.)
    assert rig.sent['accel'].command == pytest.approx(.025)
    advance(rig)
    rig.tick(1.,0.)
    assert rig.sent['accel'].command == pytest.approx(.050)


def test_old_first_release_report_needs_a_new_pair():
    rig=driving()
    advance(rig)
    rig.cruise.require_release()
    rig.tick(1.,0.)
    advance(rig)
    rig.feedback(rig.ns,.01)
    for _ in range(11):
        advance(rig)
        rig.tick(1.,0.)
    rig.feedback(rig.ns,.01)
    rig.tick(1.,0.)
    assert rig.sent['accel'].command == 0.
    advance(rig)
    rig.feedback(rig.ns,.01)
    rig.tick(1.,0.)
    assert rig.sent['accel'].command > 0.


def test_stale_speed_is_not_replaced_by_median():
    rig=driving()
    for _ in range(3):
        advance(rig)
        rig.tick(1.,0.)
    rig.ns+=600_000_000
    rig.tick(1.,0.)
    assert rig.sent['accel'].command==0.
    assert rig.gate.reason=='STALE_CRUISE_FEEDBACK'


def test_drop_after_short_target_peak_brakes_without_waiting():
    rig = driving()
    for target in (1.20, 1.23, 1.25, 1.12):
        advance(rig, 1.24)
        rig.tick(target, 0.)
    assert rig.cruise.reason == 'TARGET_DECREASE_BRAKE'
    assert rig.sent['brake'].command == pytest.approx(.60 * .12)
