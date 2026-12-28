"""Exercise actual ROS node methods offline. Only ROS transport and clock are stubbed."""
import contextlib
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
from types import SimpleNamespace as Msg
import sys
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from test_simulator_tracking import path, odom, advance
from real_planner import path as actual_path

OUT = Path(__file__).parent
class FakeNode:
    enabled = False
    def __init__(self, name):
        self.topics = {}
        self.commands = []
        self.tick = None
    def declare_parameter(self, name, default):
        assert name == 'use_preview_pid' and default is False
        return Msg(value=self.enabled)
    def create_publisher(self, cls, name, queue):
        assert name == '/cmd_vel'
        return Msg(publish=lambda m: self.commands.append((m.linear.x,m.angular.z)))
    def create_subscription(self, cls, name, callback, queue):
        self.topics[name]=callback
    def create_timer(self, interval, callback):
        assert interval == .05
        self.tick=callback

def twist():
    return Msg(linear=Msg(x=0.),angular=Msg(z=0.))
def node_module(src):
    spec=importlib.util.spec_from_file_location('replay_simulator',src)
    module=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,{'rclpy':Msg(),'rclpy.node':Msg(Node=FakeNode),
                                 'geometry_msgs.msg':Msg(Twist=twist),
                                 'nav_msgs.msg':Msg(Path=object,Odometry=object)}):
        spec.loader.exec_module(module)
    return module

modified=node_module('tinynav/platforms/simulator_control.py')
base=node_module(OUT/'baseline.py')
def create(module, enabled):
    FakeNode.enabled=enabled
    node=module.SimulatorControlNode()
    assert ('/slam/odometry_visual' in node.topics) == enabled
    assert bool(node.tick) == enabled
    return node

def check_defaults():
    a,b=create(base,False),create(modified,False)
    for speed,yaw in ((.5,.75),(.5,-.75),(.8,0),(0,.5),(-.3,0),(0,0)):
        for node in (a,b):
            node.path_callback(path(100,(5,-2,.3),speed,yaw))
    assert a.commands == b.commands
    node=create(modified,True)
    modified.monotonic=lambda:0
    node.tick()
    assert node.commands[-1] == (0,0)
    node.path_callback(path(10,(0,0,0),.5,0))
    node.odom_callback(odom(10,(0,0,0)))
    node.tick()
    assert node.commands[-1][0] > .49
    modified.monotonic=lambda:.36
    node.tick()
    assert node.commands[-1] == (0,0)
    for i in range(1,5):
        modified.monotonic=lambda:i
        node.path_callback(path(10+i,(0,0,0),.5,0))
        node.odom_callback(odom(10+i,(0,0,0)))
        node.tick()
        assert node.commands[-1][0] > .49
        if i==1:
            node.path_callback(path(10+i+.1,(0,0,0),0,0))
        if i==2:
            node.path_callback(Msg(header=path(10+i+.1,(0,0,0),0,0).header,poses=[]))
        if i==3:
            bad=odom(10+i+.1,(0,0,0))
            bad.pose.pose.position.x=math.nan
            node.odom_callback(bad)
        if i==4:
            bad=odom(10+i+.1,(0,0,0))
            bad.child_frame_id='base_link'
            node.odom_callback(bad)
        assert node.commands[-1] == (0,0)

def run(module,enabled,w,case,intervals):
    node=create(module,enabled)
    x=(0.,0.,0.)
    rows=[]
    initial=(0.,0.,0.)
    v=2/3
    samples=range(121)
    next_plan=0
    interval_idx=0
    next_odom=0
    for step in samples:
        t=step*.05
        module.monotonic=lambda:t
        if step==40 and case in ('lateral impulse','mixed','replan from observation'):
            x=(x[0]-.12*math.sin(x[2]),x[1]+.12*math.cos(x[2]),x[2]-.08)
        nominal=advance(initial,v,w,t)
        if step>=next_odom:
            if enabled: node.odom_callback(odom(100+t,x))
            if step>=next_plan:
                start=x if case=='replan from observation' else nominal
                node.path_callback(actual_path(100+t,start,v,w))
                next_plan=step+intervals[interval_idx%len(intervals)]
                interval_idx+=1
            next_odom=step+(2 if len(intervals)>1 and step%7==1 else 1)
        if enabled: node.tick()
        cmd=node.commands[-1]
        assert 0<=cmd[0]<=1 and abs(cmd[1])<=.75
        e=math.dist(nominal[:2],x[:2])
        rows.append((t,*x,*nominal,*cmd,e))
        gains=(.83,.8) if case in ('gain loss','mixed','replan from observation') else (1,1)
        x=advance(x,cmd[0]*gains[0],cmd[1]*gains[1],.05)
    return rows

def replay():
    check_defaults()
    raw=[]
    summary=[]
    for schedule, intervals in [('regular',(4,)),('jitter',(2,5,3,4))]:
        for case in ('clean','lateral impulse','gain loss','mixed','replan from observation'):
            for w in (-9/14,0.,9/28,9/14):
                a=run(base,False,w,case,intervals)
                b=run(modified,True,w,case,intervals)
                def rms(values):
                    return math.sqrt(sum(x[-1]**2 for x in values)/len(values))
                for name,values in (('original',a),('pid',b)):
                    for step in values: raw.append((schedule,case,w,name,*step))
                summary.append((schedule,case,w,round(rms(a),6),round(rms(b),6),round(a[-1][-1],6),round(b[-1][-1],6)))
    with (OUT/'replay.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(('schedule','scenario','yaw_rate','mode','time','x','y','yaw','target_x','target_y','target_yaw','cmd_v','cmd_w','error_m'))
        writer.writerows(raw)
    with (OUT/'summary.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(('schedule','scenario','yaw_rate','before_RMSE_m','after_RMSE_m','before_end_error_m','after_end_error_m'))
        writer.writerows(summary)
    return summary

with contextlib.redirect_stdout(io.StringIO()):
    results=replay()
print('Default equivalence, opt-in wiring, malformed odometry, empty plan, explicit stop and timeout passed.')
for row in results: print(*row)
print('Mean RMS by scenario:')
for case in dict.fromkeys(x[1] for x in results):
    values=[x for x in results if x[1]==case]
    print(case, np.array([x[3:5] for x in values]).mean(axis=0))
