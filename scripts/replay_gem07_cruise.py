#!/usr/bin/env python3
"""Deterministic replay of GEM07's production PACMod execution tick, without DDS or CAN.

Set PYTHONPATH to the chosen worktree's src/sly_lane_following. Inputs are the
already-selected request/status and recorded PACMod sensor callbacks. Commands
are captured in memory. Recorded commands are read separately as references.
"""
import argparse
import csv
import json
import math
import sqlite3
from pathlib import Path
from types import SimpleNamespace as NS

import yaml
from diagnostic_msgs.msg import DiagnosticArray
from pacmod2_msgs.msg import (GlobalCmd, GlobalRpt, PositionWithSpeed, SystemCmdFloat,
                              SystemCmdInt, SystemRptFloat, SystemRptInt, VehicleSpeedRpt)
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from std_msgs.msg import String
from sly_lane_following.adapter import Adapter
from sly_lane_following.control import CommandGate

STATUS = '/sly/control/status'
EVENT = '/sly/control/startup_event'
SENSORS = {'vehicle_speed_rpt': VehicleSpeedRpt, 'brake_rpt': SystemRptFloat,
           'shift_rpt': SystemRptInt, 'global_rpt': GlobalRpt, 'steering_rpt': SystemRptFloat}
TYPES = {**{'/pacmod/'+k: v for k,v in SENSORS.items()}, STATUS: DiagnosticArray, EVENT: String,
         '/pacmod/accel_cmd': SystemCmdFloat, '/pacmod/brake_cmd': SystemCmdFloat}


def load(directory):
    meta = yaml.safe_load((directory/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    events, missing = [], []
    for name in meta['relative_file_paths']:
        path = directory/name
        if not path.is_file():
            missing.append(name)
            continue
        db = sqlite3.connect(path.resolve().as_uri()+'?immutable=1&mode=ro', uri=True)
        try:
            topics = {i:topic for i,topic in db.execute('SELECT id,name FROM topics') if topic in TYPES}
            sql = 'SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN (' + ','.join('?'*len(topics))+')'
            for ns, i, data in db.execute(sql, tuple(topics)):
                topic = topics[i]
                msg = deserialize_message(data,TYPES[topic])
                if topic==STATUS:
                    msg = {kv.key:kv.value for kv in msg.status[0].values}
                elif topic==EVENT:
                    msg = json.loads(msg.data)
                events.append((ns,topic,msg))
        finally:
            db.close()
    return sorted(events,key=lambda it:it[0]),missing


class ReplayAdapter(Adapter):
    """Replace only the ROS clock, transport, and operator/session harness."""
    def __init__(self, config):
        self.cfg = config
        self.types = (GlobalCmd,SystemCmdFloat,SystemCmdInt,PositionWithSpeed)
        self.sent = {}
        self.pubs = {k:NS(publish=lambda m,key=k:self.sent.update({key:m}))
                     for k in ('global','steering','accel','brake','shift')}
        self.gate = CommandGate()
        self.modular_stack = True
        self.enabled_report = self.ever_armed = self.override = self.bus_fault = False
        self.gear = 2
        self.speed = self.brake = 0.
        self.e4_state = 'IDLE'
        self.phase_at = 0.
        self.feedback_time = -math.inf
        self.report_times = {}
        self.release_after_ns = None
        self.release_last_ns = self.release_count = 0
        self.release_failure = ''
        self.start_markers = set()
        self.mission = NS(event_station=None,range_wait=False,range_misses=0,
                          lane=NS(mode='dual'),state='LANE_TRACK')
        self.selection = NS(source='AUTO')
        if 'steering_wheel_rate' in config:
            from sly_lane_following.gem07_cruise import CruiseControl
            self.cruise = CruiseControl()
        self.cruise_diagnostics = {}
        self.ns = 0

    def start_marker(self,event,**detail):
        self.start_markers.add(event)

    def now(self):
        return self.ns*1e-9

    age_clock = now

    def get_clock(self):
        return NS(now=lambda:Time(nanoseconds=self.ns))

    def get_logger(self):
        return NS(info=lambda message:None)

    def apply_status(self,z):
        permitted = z['enabled']=='True'
        target = float(z['speed'])
        if permitted and target>0 and not self.ever_armed:
            self.ever_armed = self.gate.enabled = True
            self.set_e4_state('ENABLING')
            self.start_markers.clear()
        if not permitted and self.gate.enabled:
            self.gate.disarm(z['reason'])
        self.mission.state = z['state']
        self.mission.range_wait = z['stop_range_wait']=='True'
        self.mission.event_station = None if z['event_station_m']=='None' else float(z['event_station_m'])
        self.mission.lane.mode = z.get('path_source','none')
        self.selection.source = z['command_source']
        self.sent.clear()
        if self.ever_armed:
            self.send_e4(target,float(z['steering']))

    def event_feedback(self,topic,msg):
        if topic=='/pacmod/global_rpt':
            self.on_global(msg)
        else:
            key = {'/pacmod/brake_rpt':'brake','/pacmod/shift_rpt':'gear',
                   '/pacmod/steering_rpt':'steering'}[topic]
            self.report(key,msg)


def replay(directory, config):
    events, missing = load(directory)
    rig = ReplayAdapter(yaml.safe_load(config.read_text()))
    # Status records the acquisition stamp of the last vehicle-speed callback
    # used by THAT tick. Do not advance to a later recorder-visible sample.
    speeds = [(m.header.stamp.sec*10**9+m.header.stamp.nanosec,t,m)
              for t,topic,m in events if topic=='/pacmod/vehicle_speed_rpt']
    speeds.sort(key=lambda item:item[0])
    cursor = 0
    output = []
    markers = [(t,m) for t,topic,m in events if topic==EVENT]
    reference = [(t,m.command) for t,topic,m in events if topic=='/pacmod/brake_cmd']
    for ns,topic,msg in events:
        rig.ns = ns
        if topic==STATUS:
            if 'odom_stamp' not in msg:
                if msg['enabled'] == 'False' and not rig.ever_armed:
                    continue
                raise ValueError('Replay requires per-tick speed acquisition stamp')
            stamp = round(float(msg['odom_stamp'])*1e9) if msg['odom_stamp']!='None' else 0
            while cursor<len(speeds) and speeds[cursor][0]<=stamp+512 and speeds[cursor][1]<=ns:
                _,rx,feedback=speeds[cursor]
                rig.ns=rx
                rig.on_speed(feedback)
                cursor+=1
            rig.ns=ns
            rig.apply_status(msg)
            if 'accel' not in rig.sent or 'brake' not in rig.sent:
                continue
            output.append(dict(ns=ns,speed=rig.speed,target=float(msg['speed']),state=msg['state'],
                recorded_phase=msg['e4_state'],phase=rig.e4_state,source=msg['command_source'],
                brake_feedback=rig.brake,throttle=rig.sent['accel'].command,
                brake=rig.sent['brake'].command,reason=rig.cruise_diagnostics.get('cruise_reason',''),
                pending=bool(getattr(getattr(rig,'cruise',None),'release_required',False))))
        elif topic.startswith('/pacmod/') and topic.endswith('_rpt') and topic!='/pacmod/vehicle_speed_rpt':
            rig.event_feedback(topic,msg)
    return output,markers,reference,missing


def groups(rows):
    import itertools
    return [list(items) for braking,items in itertools.groupby(rows,key=lambda r:r['brake']>0) if braking]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('config',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    rows,markers,reference,missing=replay(args.bag,args.config)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('w') as output:
        writer=csv.DictWriter(output,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    auto=[r for r in rows if r['recorded_phase']=='DRIVING' and r['source']=='AUTO' and r['target']>0]
    # Split at all non-cruise intervals and missing splits.
    groups_auto=[]
    for r in auto:
        if not groups_auto or r['ns']-groups_auto[-1][-1]['ns']>120_000_000:
            groups_auto.append([])
        groups_auto[-1].append(r)
    bs=[g for part in groups_auto for g in groups(part)]
    print('auto cruise',len(auto),'brake entries/ticks',len(bs),sum(map(len,bs)),'missing',missing)
    if 'lite' in str(args.bag):
        start=next(t for t,e in markers if e['event']=='THROTTLE_PUBLISHED')
        end=next(t for t,e in markers if e['event']=='PERMIT_WITHDRAWN')
        window=[r for r in rows if start<=r['ns']<end]
        bs=groups(window)
        ref=groups([{'brake':v} for t,v in reference if start<=t<end])
        print('recorded',len(ref),sum(map(len,ref)))
        print('first throttle to U',len(window),'brake entries/ticks',len(bs),sum(map(len,bs)),
              'entry seconds',[round((g[0]['ns']-start)/1e9,3) for g in bs],
              'positive throttle with high feedback',sum(r['throttle']>0 and r['brake_feedback']>.02 for r in window),
              'positive throttle during pending release',sum(r['throttle']>0 and r['pending'] for r in window))
    print('phases',sorted({r['phase'] for r in rows}))


if __name__=='__main__':
    main()
