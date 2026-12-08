"""Camera-only homing; travel is open-loop, never consumes odometry or TF."""
import json
import math
import statistics
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from .math_core import correction, limit


class Mission(Node):
    def __init__(self):
        super().__init__('return_mission')
        for k, v in dict(estimate_topic='/camera/estimate', wait_seconds=2., auto_return=False,
                         camera_tolerance=.008, travel_speed=.5, camera_gain=2.8,
                         camera_speed=.35, settle_seconds=.15, confirm_frames=3,
                         camera_max_age=.5, goal_wait_seconds=5., max_goal_distance=2.,
                         max_leg_seconds=40., max_correction_seconds=20.,
                         reference_frames=5, reference_spread=.02).items():
            self.declare_parameter(k, v)
        for k in ('travel_speed','camera_speed','camera_gain','camera_tolerance','camera_max_age','max_goal_distance','max_leg_seconds','max_correction_seconds','goal_wait_seconds','reference_spread','confirm_frames','reference_frames'):
            if not math.isfinite(self.p(k)) or self.p(k)<=0:
                raise ValueError(k+' must be positive')
        for k in ('wait_seconds','settle_seconds'):
            if not math.isfinite(self.p(k)) or self.p(k)<0: raise ValueError(k+' must be nonnegative')
        if self.p('travel_speed')>.5 or self.p('camera_speed')>.5: raise ValueError('speed exceeds plant limit')
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.status=self.create_publisher(String,'/mission/state',10)
        self.create_subscription(String,self.p('estimate_topic'),self.on_camera,10)
        self.create_subscription(PoseStamped,'/goal_pose',self.goal,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.goal,10)
        self.create_subscription(String,'/mission/command',self.command,10)
        self.task_done_srv=self.create_service(Trigger,'/mission/task_done',self.task_done)
        self.pending=None; self.ref=None; self.samples=[]; self.cam=None
        self.ct=-math.inf; self.seq=0; self.used_seq=-1; self.good=0
        self.velocity=(0.,0.); self.duration=0.; self.leg_started=None
        self.enter('INITIALIZING','Waiting for startup camera reference')
        self.create_timer(.05,self.tick)

    def p(self,k): return self.get_parameter(k).value
    def now(self): return time.monotonic()
    def enter(self,state,reason=''):
        self.state=state; self.reason=reason; self.started=self.now(); self.good=0
        self.get_logger().info(state+': '+reason)
    def fresh(self): return self.cam is not None and self.now()-self.ct<self.p('camera_max_age')
    def on_camera(self,m):
        previous=self.ct; self.ct=self.now(); self.seq+=1; self.cam=None
        try:
            d=json.loads(m.data)
            z,y=float(d['range_m']),float(d['offset_m'])
            if d.get('valid',True) is True and math.isfinite(z) and math.isfinite(y) and z>0:
                self.cam=(z,y)
        except (ValueError,KeyError,TypeError,AttributeError): pass
        if self.state!='INITIALIZING' or self.ref is not None: return
        if self.cam is None or self.ct-previous>self.p('camera_max_age'): self.samples.clear()
        if self.cam is None: return
        self.samples.append(self.cam)
        self.samples=self.samples[-self.p('reference_frames'):]
        if len(self.samples)==self.p('reference_frames'):
            med=tuple(statistics.median(s[i] for s in self.samples) for i in range(2))
            if max(math.dist(s,med) for s in self.samples)<=self.p('reference_spread'):
                self.ref=med
                self.enter('WAIT_SENSOR' if self.pending is not None else 'READY','Startup reference locked')
    def goal(self,m):
        if self.state not in ('INITIALIZING','READY','DONE','WAIT_SENSOR','ABORT'):
            self.get_logger().warning('Goal rejected: mission active'); return
        if self.state=='ABORT':
            self.get_logger().warning('Restart launch at intended home after ABORT'); return
        if m.header.frame_id not in ('odom','home'):
            self.get_logger().warning('Goal rejected: use home fixed frame'); return
        p=m.pose.pose.position if hasattr(m.pose,'pose') else m.pose.position
        if not all(math.isfinite(a) for a in (p.x,p.y)) or math.hypot(p.x,p.y)>self.p('max_goal_distance'):
            self.get_logger().warning('Goal rejected: invalid or too distant'); return
        self.pending=(p.x,p.y)
        if self.ref is not None: self.enter('WAIT_SENSOR','Goal queued')
        else: self.reason='Goal queued; waiting for startup reference'
    def command(self,m):
        if m.data.strip().lower()=='stop':
            self.pending=None; self.enter('ABORT','Stopped by user'); self.pub.publish(Twist())
    def task_done(self, request, response):
        if self.state != 'WAIT':
            response.success=False
            response.message=f'Return rejected: current state is {self.state}'
            self.get_logger().warning(response.message)
            return response
        self.enter('RETURN','Task completed: return requested via service')
        self.leg_started=None
        response.success=True
        response.message='Return request accepted'
        return response
    def tick(self):
        v=(0.,0.); now=self.now(); elapsed=now-self.started
        if self.state=='WAIT_SENSOR':
            if self.fresh():
                # Camera-derived displacement relative to the fixed startup reference.
                delta=correction(self.ref,self.cam)
                # goal is expressed relative to startup home, not simulator position.
                displacement=tuple(a+b for a,b in zip(self.pending,delta))
                self.pending=None
                self.duration=math.hypot(*displacement)/self.p('travel_speed')
                if self.duration>self.p('max_leg_seconds'): self.enter('ABORT','Travel duration exceeds limit')
                else:
                    # exact normalization for all nonzero distances
                    self.velocity=tuple(a/max(self.duration,1e-9) for a in displacement)
                    self.enter('OUTBOUND','Open-loop travel'); self.leg_started=None
            elif elapsed>=self.p('goal_wait_seconds'):
                self.pending=None; self.enter('READY','Goal expired: no fresh camera estimate')
        elif self.state in ('OUTBOUND','RETURN'):
            if self.leg_started is None: self.leg_started=now
            if now-self.leg_started>=self.duration:
                if self.state=='OUTBOUND':
                    self.enter('WAIT','Waiting for /mission/task_done service' if not self.p('auto_return') else 'Automatic return delay')
                else: self.enter('SETTLE')
                self.leg_started=None
            else:
                sign=1. if self.state=='OUTBOUND' else -1.
                v=tuple(sign*a for a in self.velocity)
        elif self.state=='WAIT' and self.p('auto_return') and elapsed>=self.p('wait_seconds'):
            self.enter('RETURN','Reverse recorded velocity and duration'); self.leg_started=None
        elif self.state=='SETTLE' and elapsed>=self.p('settle_seconds'):
            self.enter('CORRECT'); self.used_seq=self.seq; self.settle_seq=self.seq
        elif self.state=='CORRECT':
            if elapsed>=self.p('max_correction_seconds'): self.enter('ABORT','Correction timeout')
            elif self.fresh() and self.seq!=self.settle_seq:
                e=correction(self.ref,self.cam)
                if math.hypot(*e)<self.p('camera_tolerance'):
                    if self.seq!=self.used_seq: self.good+=1
                    if self.good>=self.p('confirm_frames'): self.enter('DONE','Camera homing complete')
                else:
                    self.good=0; v=limit(tuple(self.p('camera_gain')*a for a in e),self.p('camera_speed'))
                self.used_seq=self.seq
            else: self.good=0
        m=Twist(); m.linear.x,m.linear.y=v; self.pub.publish(m)
        e=correction(self.ref,self.cam) if self.ref is not None and self.fresh() else None
        self.status.publish(String(data=json.dumps(dict(state=self.state,reason=self.reason,pending_goal=self.pending,
            reference=self.ref,reference_samples=len(self.samples),camera_ready=self.fresh(),camera=self.cam if self.fresh() else None,
            camera_error_m=math.hypot(*e) if e is not None else None,correction_xy_m=e,
            confirmation_frames=self.good,state_elapsed_s=round(self.now()-self.started,3),travel_duration_s=self.duration))))


def main():
    rclpy.init(); n=Mission()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): n.pub.publish(Twist())
        n.destroy_node(); rclpy.try_shutdown()