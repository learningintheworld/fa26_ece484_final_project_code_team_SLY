"""Keyboard angle memory, geometric witnesses, and disabled-only recovery."""
import math
from types import SimpleNamespace as NS
import pytest
from sly_lane_following.gem07_mission import CommandSelection
from sly_lane_following.terminal_permit import OperatorLink, packet
import socket


def test_front_angle_roundtrip_at_band_endpoint():
    from sly_lane_following.control import inside_entry_band
    lo, hi = -0.1047197551196597, 0.06108652381980162
    assert inside_entry_band(math.nextafter(lo, -math.inf), (lo, hi))
    assert not inside_entry_band(lo - 1e-8, (lo, hi))


def test_increment_hold_handback_and_brake():
    limit=math.radians(35)
    select=CommandSelection(2.,limit,.6)
    lane=NS(stamp=1.,error=lambda:'',aligned=lambda:True)
    mission=NS(armed=True,lane=lane,handoff=True,wait_lane_recovery=False,
               terminal_limit=2.,speed=.3,event_station=None)
    def tick(t, keys, actual, braked=False):
        lane.stamp=t
        return select.select(t,mission,(.3,-.25),set(keys),braked,measured_front=actual)
    tick(1.,'W',.2)
    assert tick(1.05,'WA',.2)[1] == pytest.approx(.23)
    assert tick(1.10,'W',.215)[1] == pytest.approx(.23)
    assert tick(1.15,'WD',.22)[1] == pytest.approx(.2)
    assert tick(1.20,'',.18)[1] == pytest.approx(.15)
    tick(1.25,'W',-.2)
    assert tick(1.30,'S',-.2,True)==(0.,0.)
    assert select.manual_angle is None
    assert tick(1.35,'W',.1)[1]==pytest.approx(.1)


@pytest.mark.parametrize('change,reason',[
    ({'dry':True},'OBSERVE_ONLY'),({'gear':3},'REQUIRE_STATIONARY_NEUTRAL'),
    ({'enabled_report':True},'REQUIRE_DISARMED_DISABLED'),({'speed':.33},'REQUIRE_STATIONARY_NEUTRAL'),
    ({'feedback_time':7.},'STALE_FEEDBACK_OR_SESSION'),({'bus_fault':True},'PACMOD_BUS_FAULT'),
    ({'competing':lambda:True},'COMPETING_PUBLISHER'),({'clear_pending_ns':1},'CLEAR_PENDING')])
def test_clear_interlocks_send_no_commands(change,reason):
    pytest.importorskip('rclpy')
    from sly_lane_following.m4_adapter import HighbayAdapter
    sent=[]
    obj=NS(dry=False,modular_stack=True,mission=NS(armed=False),ever_armed=False,gear=2,
           enabled_report=False,e4_state='RELEASED',competing=lambda:False,bus_fault=False,
           speed=0.,now=lambda:10.,age_clock=lambda:10.,feedback_time=10.,alive_stamp=10.,
           report_times=dict.fromkeys(('gear','global','brake','steering'),10.),
           clear_pending_ns=None,override=True,global_command=lambda *a,**kw:sent.append(kw))
    vars(obj).update(change)
    assert HighbayAdapter.clear_operator_override(obj)==(False,reason)
    assert not sent


def test_single_clear_socket_never_grants_or_replays(monkeypatch,tmp_path):
    addr=str(tmp_path/'operator')
    monkeypatch.setattr('sly_lane_following.terminal_permit.operator_address',lambda:addr)
    events=[]
    link=OperatorLink()
    try:
        with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as peer:
            peer.connect(addr)
            peer.send(packet('CLEAR_OVERRIDE'))
            peer.send(packet('START'))
            def cleared():
                events.append('clear')
                return True,'pending'
            link.poll(lambda:pytest.fail('C granted a lease'),lambda:pytest.fail('C resumed'),cleared)
            # Some Linux kernels reset a connection closed with a second unread packet.
            try:
                assert peer.recv(256) == b'CLEAR pending'
            except ConnectionResetError:
                pass
            assert events == ['clear'] and not link.connected()
    finally:
        link.close()
