"""Exercise actual mission callbacks with a deterministic clock and ROS stubs."""
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS

from omni_return_sim.math_core import estimate, render


def test_camera_only_repeated_homing(monkeypatch):
    class Pub:
        def publish(self, m): self.last=m
    class Node:
        def __init__(self, name): self.params={}; self.subs=[]; self.services=[]
        def declare_parameter(self,k,v): self.params[k]=v
        def get_parameter(self,k): return NS(value=self.params[k])
        def create_publisher(self,*a): return Pub()
        def create_subscription(self,t,topic,*a): self.subs.append(topic)
        def create_service(self,t,topic,callback):
            self.services.append(topic); return NS(callback=callback)
        def create_timer(self,*a): pass
        def get_logger(self): return NS(info=lambda *a:None,warning=lambda *a:None)
    class Twist:
        def __init__(self): self.linear=NS(x=0.,y=0.)
    for name,attrs in {'rclpy':{},'rclpy.node':{'Node':Node},'geometry_msgs':{},'geometry_msgs.msg':{'Twist':Twist,'PoseStamped':object,'PoseWithCovarianceStamped':object},'std_msgs':{},'std_msgs.msg':{'String':NS},'std_srvs':{},'std_srvs.srv':{'Trigger':object}}.items():
        mod=ModuleType(name); mod.__dict__.update(attrs); monkeypatch.setitem(sys.modules,name,mod)
    spec=importlib.util.spec_from_file_location('omni_return_sim.mission_test',Path(__file__).parents[1]/'omni_return_sim/mission.py')
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    clock=[0.]; monkeypatch.setattr(mod.Mission,'now',lambda self:clock[0]); n=mod.Mission()
    assert '/odom' not in n.subs
    assert '/mission/task_done' not in n.subs
    assert '/mission/task_done' in n.services
    response=n.task_done(None, NS())
    assert response.success is False and 'INITIALIZING' in response.message
    assert n.state=='INITIALIZING'
    pos=[0.,0.]
    def camera():
        z,_,y=estimate(render(*pos)); n.on_camera(NS(data=json.dumps(dict(valid=True,range_m=z,offset_m=y))))
    def goal(x,y): n.goal(NS(header=NS(frame_id='home'),pose=NS(position=NS(x=x,y=y))))
    goal(.8,.4)
    for _ in range(4): camera(); n.tick(); clock[0]+=.05; assert n.state=='INITIALIZING'; assert n.pub.last.linear.x==0.
    camera(); n.tick(); ref=n.ref; assert ref is not None
    for j,target in enumerate(((.8,.4),(-.6,-.3))):
        if j: goal(*target)
        waited=0
        for _ in range(700):
            camera(); n.tick(); v=n.pub.last.linear
            for i,a in enumerate((v.x,v.y)): pos[i]+=.05*a*(.8 if a<0 else 1.)
            clock[0]+=.05
            if n.state=='WAIT':
                assert v.x==v.y==0.
                waited+=1
                if waited==1:
                    goal(.1,.1)
                    assert n.state=='WAIT'
                if waited==100:
                    response=n.task_done(None, NS())
                    assert response.success is True
                    assert n.state=='RETURN'
                    response=n.task_done(None, NS())
                    assert response.success is False and 'RETURN' in response.message
                    assert n.state=='RETURN'
            if n.state in ('DONE','ABORT'): break
        assert waited==100
        assert n.state=='DONE'
        assert n.ref==ref
        assert math.hypot(*pos)<.012