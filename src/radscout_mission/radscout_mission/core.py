"""Supervised, odometry-based waypoint survey with simple reactive avoidance.

Ground-truth pose used in this version. No SLAM, global planner or validated
autonomy is claimed. Return-to-start is a commanded goal, not a guarantee.
"""
import math
from dataclasses import dataclass
from radscout_safety.policy import Clearance,angle_wrap,clamp

@dataclass(frozen=True)
class Pose:
    x:float;y:float;yaw:float

class SurveyMission:
    def __init__(self,waypoints,arrival=.24,speed=.075,yaw_limit=.15,dwell=3.,index_limit=85.,leg_timeout=120.,stagnation=25.):
        if not waypoints or not all(len(p)==2 and all(math.isfinite(x) for x in p) for p in waypoints):
            raise ValueError('at least one finite xy waypoint required')
        self.waypoints=tuple(tuple(p) for p in waypoints)
        self.arrival=clamp(arrival,.10,.40);self.speed=clamp(speed,.01,.10);self.yaw_limit=clamp(yaw_limit,.03,.18)
        self.dwell=max(.5,dwell);self.index_limit=max(0.,index_limit);self.leg_timeout=max(10.,leg_timeout)
        self.stagnation=max(5.,stagnation);self.state='IDLE';self.reason='awaiting operator mission start'
        self.route=[];self.i=0;self.started=0.;self.leg_started=0.;self.progress_at=0.;self.best=math.inf
        self.dwell_started=0.;self.turn_sign=0.;self.avoid_until=0.
    def start(self,now,pose,enabled):
        if self.state in ('SURVEY','DWELL','RETURN'):return False,'mission already active'
        if not enabled or pose is None or not all(math.isfinite(v) for v in (pose.x,pose.y,pose.yaw)):
            return False,'valid odometry and enabled mission mode required'
        self.route=list(self.waypoints)+[(pose.x,pose.y)]
        self.i=0;self.state='SURVEY';self.reason='operator approved survey'
        self.started=self.leg_started=self.progress_at=now;self.best=math.inf;self.turn_sign=0.;self.avoid_until=0.
        return True,self.reason
    @property
    def active(self):return self.state in ('SURVEY','DWELL','RETURN')
    @property
    def target(self):return self.route[self.i] if self.i<len(self.route) else None
    def abort(self,reason):self.state='ABORTED';self.reason=reason
    def next(self,now):
        self.i+=1
        if self.i>=len(self.route):self.state='COMPLETE';self.reason='return-to-start tolerance reached';return
        self.state='RETURN' if self.i==len(self.route)-1 else 'SURVEY'
        self.reason='returning to captured starting position' if self.state=='RETURN' else 'next survey waypoint'
        self.leg_started=self.progress_at=now;self.best=math.inf;self.turn_sign=0.;self.avoid_until=0.
    def step(self,now,pose,clearance,index,enabled):
        zero=(0.,0.,0.)
        if not self.active:return zero
        if not enabled or pose is None or clearance is None or index is None or not math.isfinite(index):
            self.abort('mission telemetry or supervisor enable lost');return zero
        if index>self.index_limit:
            self.abort('fictional survey trigger exceeded (not a radiological threshold)');return zero
        if now<self.started:
            self.abort('simulation time reset');return zero
        if self.state=='DWELL':
            if now-self.dwell_started>=self.dwell:self.next(now)
            return zero
        if now-self.leg_started>self.leg_timeout:self.abort('waypoint timed out');return zero
        tx,ty=self.target
        distance=math.hypot(tx-pose.x,ty-pose.y)
        if distance<=self.arrival:
            if self.state=='RETURN':self.next(now)
            else:self.state='DWELL';self.dwell_started=now;self.reason='collecting samples at waypoint'
            return zero
        # Monitor significant improvement; no unbounded attempts.
        if self.best-distance>.04:
            self.best=distance;self.progress_at=now
        if now-self.progress_at>self.stagnation:
            self.abort('no significant waypoint progress');return zero
        if clearance.closest<.38:
            self.reason='near-obstacle hold';return zero
        # Reactive detour: turn away from nearest front blockage, then short
        # low-speed advance. Supervisor independently bounds each command.
        if clearance.front<.65:
            if self.turn_sign==0:self.turn_sign=1. if clearance.left>=clearance.right else -1.
            self.avoid_until=now+1.6
            self.reason='reactive laser detour'
            return 0.,0.,self.turn_sign*self.yaw_limit
        if now<self.avoid_until:
            self.reason='short detour advance'
            return min(.04,self.speed),0.,0.
        self.turn_sign=0.
        heading=angle_wrap(math.atan2(ty-pose.y,tx-pose.x)-pose.yaw)
        w=clamp(1.2*heading,-self.yaw_limit,self.yaw_limit)
        v=0. if abs(heading)>.35 else self.speed*max(.25,1.-abs(heading)/.35)*min(1.,distance/.55)
        self.reason='returning to start' if self.state=='RETURN' else 'tracking survey waypoint'
        return v,0.,w
