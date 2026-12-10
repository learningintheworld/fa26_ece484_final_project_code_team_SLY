"""Exercise the GEM07 execution tick with timestamped PACMod messages, without a bus."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
import yaml

pytest.importorskip('pacmod2_msgs.msg')
from pacmod2_msgs.msg import SystemRptFloat, SystemRptInt

from sly_lane_following.adapter import Adapter
from sly_lane_following.control import CommandGate

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from e4_operator import release_notice


class Rig:
    report = Adapter.report
    abort_brake_release = Adapter.abort_brake_release
    set_e4_state = Adapter.set_e4_state
    now = age_clock = lambda self: self.ns / 1e9
    feedback_receipt = Adapter.feedback_receipt
    tick = Adapter.send_e4

    def __init__(self):
        from pacmod2_msgs.msg import GlobalCmd, SystemCmdFloat, SystemCmdInt, PositionWithSpeed
        self.types = GlobalCmd, SystemCmdFloat, SystemCmdInt, PositionWithSpeed
        self.ns = 10000000000
        config = Path(__file__).resolve().parents[1] / "config" / "e4_gem07.yaml"
        self.cfg = yaml.safe_load(config.read_text())
        self.modular_stack = self.enabled_report = self.ever_armed = True
        self.gate = CommandGate()
        self.gate.enabled = True
        self.override = False
        from sly_lane_following.gem07_cruise import CruiseControl
        self.cruise, self.cruise_diagnostics = CruiseControl(), {}
        self.get_logger = lambda: NS(info=lambda message: None)
        self.selection = NS(source='KEYBOARD')
        self.mission = NS(state='WAIT_LANE', lane=None, event_station=None, range_misses=0, range_wait=False)
        self.release_failure = ''
        self.e4_state = 'SHIFTING'
        self.phase_at = self.age_clock()-.1
        self.brake, self.gear, self.speed = .7, 3, 0.
        self.feedback_time = self.now()
        self.report_times = dict.fromkeys(['brake','gear','global'], self.now())
        self.sent = {}
        self.events = []
        self.pubs = {k:NS(publish=lambda msg, name=k:self.sent.update({name:msg}))
                     for k in ['accel','brake','shift','steering']}

    def start_marker(self, event, **detail):
        self.events.append(event)

    def global_command(self, enabled):
        self.sent['enable'] = enabled

    def get_clock(self):
        return NS(now=lambda:NS(nanoseconds=self.ns))

    def feedback(self, stamp, output, key='brake'):
        msg = SystemRptFloat(output=float(output)) if key=='brake' else SystemRptInt(output=output)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        self.report(key, msg)


def test_release_sequence():
    rig = Rig()
    rig.tick(.4,0.)
    start = rig.ns
    assert rig.e4_state == 'RELEASING_BRAKE'
    assert rig.sent['accel'].command == rig.sent['brake'].command == 0.
    assert release_notice(rig.e4_state, '')
    for delta, value, count in [(-10,0,0),(0,0,0),(10,.007,1),(10,.007,1),(9,.001,1),
                                (20,.021,0),(30,.015,1),(40,.020,2)]:
        rig.ns += 1000
        rig.feedback(start+delta,value)
        assert rig.release_count == count
        if count < 2:
            rig.tick(.4,0.)
            assert rig.sent['accel'].command == 0.
    rig.tick(.4,0.)
    rig.tick(.4,0.)
    assert rig.sent['accel'].command == pytest.approx(.21)
    assert rig.events.index('BRAKE_RELEASE_CONFIRMED') < rig.events.index('THROTTLE_PUBLISHED')


@pytest.mark.parametrize('reason', ['BRAKE_RELEASE_TIMEOUT','GEAR_CHANGED','FORWARD_REQUEST_WITHDRAWN','MANUAL_OVERRIDE','PERMIT_WITHDRAWN'])
def test_aborted_release(reason):
    rig = Rig()
    rig.tick(.4,0.)
    if reason == 'GEAR_CHANGED':
        rig.feedback(rig.ns,2,'gear')
        rig.feedback(rig.ns,3,'gear')
    elif reason == 'BRAKE_RELEASE_TIMEOUT':
        rig.ns += 3000000000
    elif reason == 'MANUAL_OVERRIDE':
        rig.override = True
    elif reason == 'PERMIT_WITHDRAWN':
        rig.gate.disarm(reason)
    rig.tick(0. if reason=='FORWARD_REQUEST_WITHDRAWN' else .4,0.)
    assert not rig.gate.enabled and rig.release_failure == reason
    assert rig.sent['accel'].command == 0.
    assert 'BRAKE_RELEASE_ABORTED' in rig.events
    assert reason in release_notice(rig.e4_state, rig.release_failure)


def test_first_pullaway_cap_handoff_and_no_retry():
    rig = Rig()
    rig.tick(2., 0.)
    for _ in range(2):
        rig.ns += 10_000_000
        rig.feedback(rig.ns, 0.)
    rig.tick(2., 0.)
    assert rig.sent['accel'].command == pytest.approx(.21)
    for dt, acceleration in [(1., .39), (1., .57), (.5, .57)]:
        rig.ns += int(dt * 1e9)
        rig.feedback_time = rig.now()
        rig.report_times.update(dict.fromkeys(('brake', 'global', 'gear'), rig.now()))
        rig.tick(2., 0.)
        assert rig.sent['accel'].command == pytest.approx(acceleration)
    rig.cruise.observe_speed(rig.ns, .03, True)
    rig.speed = .03
    rig.tick(2., 0.)
    assert rig.e4_state == 'DRIVING' and rig.sent['accel'].command == .5
    rig.speed = 0.
    rig.tick(2., 0.)
    assert rig.sent['accel'].command == .5
    rig.tick(0., 0.)
    assert rig.sent['accel'].command == 0.


def test_no_motion_expires_with_fresh_reports():
    rig = Rig()
    rig.tick(2., 0.)
    for _ in range(2):
        rig.ns += 10_000_000
        rig.feedback(rig.ns, 0.)
    rig.tick(2., 0.)
    rig.ns += 4_000_000_000
    rig.feedback_time = rig.now()
    rig.report_times.update(dict.fromkeys(('brake', 'global', 'gear'), rig.now()))
    rig.tick(2., 0.)
    assert not rig.gate.enabled and rig.gate.reason == 'NO_MOTION_AFTER_START'
    assert rig.sent['accel'].command == 0. and rig.sent['brake'].command > 0.
