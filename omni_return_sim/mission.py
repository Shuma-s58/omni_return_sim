"""Single-capture camera homing with fixed, open-loop motions."""
import json
import math
import time
import uuid

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .math_core import correction

PURPOSE = dict(INITIALIZING='reference', WAIT_OUTBOUND_IMAGE='outbound',
               WAIT_RETURN_IMAGE='return', WAIT_CORRECTION_IMAGE='correction',
               WAIT_VERIFY_IMAGE='verify')


class Mission(Node):
    def __init__(self):
        super().__init__('return_mission')
        defaults = dict(estimate_topic='/florence2/estimate',
                        capture_request_topic='/florence2/capture_request',
                        travel_speed=.15, camera_tolerance=.03, settle_seconds=.5,
                        recognition_timeout=30., max_recognition_attempts=3,
                        observation_total_timeout=90., correction_speed=.05,
                        max_correction_distance=.30, max_correction_move_seconds=8.,
                        max_goal_distance=.5, max_leg_seconds=10.,
                        wait_seconds=2., auto_return=False)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        for key in ('travel_speed', 'camera_tolerance', 'recognition_timeout',
                    'max_recognition_attempts', 'observation_total_timeout',
                    'correction_speed', 'max_correction_distance',
                    'max_correction_move_seconds', 'max_goal_distance', 'max_leg_seconds'):
            value = self.p(key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(key + ' must be positive and finite')
        if not isinstance(self.p('max_recognition_attempts'), int):
            raise ValueError('max_recognition_attempts must be an integer')
        for key in ('settle_seconds', 'wait_seconds'):
            if not math.isfinite(self.p(key)) or self.p(key) < 0:
                raise ValueError(key + ' must be nonnegative and finite')
        if self.p('travel_speed') > .5 or self.p('correction_speed') > .5:
            raise ValueError('speed exceeds plant limit')
        if not self.p('estimate_topic') or not self.p('capture_request_topic'):
            raise ValueError('Topic names must not be empty')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/mission/state', 10)
        self.requests = self.create_publisher(String, self.p('capture_request_topic'), 10)
        self.create_subscription(String, self.p('estimate_topic'), self.on_camera, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.goal, 10)
        self.create_subscription(String, '/mission/command', self.command, 10)
        self.task_done_srv = self.create_service(Trigger, '/mission/task_done', self.task_done)
        self.pending = self.ref = self.source_id = self.observation = self.request = None
        self.attempts = 0
        self.velocity = (0., 0.)
        self.duration = 0.
        self.leg_started = None
        self.correction_passes_completed = 0
        self.last_clock = (self.now(), self.wall_ns())
        self.enter('INITIALIZING', 'Waiting for startup reference')
        self.create_timer(.05, self.tick)

    def p(self, key):
        return self.get_parameter(key).value

    def now(self):
        return time.monotonic()

    def wall_ns(self):
        return time.time_ns()

    def stop(self):
        self.pub.publish(Twist())

    def enter(self, state, reason=''):
        self.state, self.reason, self.started = state, reason, self.now()
        self.request = None
        if state in PURPOSE:
            self.observation = None
            self.attempts = 0
            self.observation_started = self.now()
        self.get_logger().info(state + ': ' + reason)
        if state in ('ABORT', 'DONE'):
            self.stop()

    def abort(self, reason):
        self.pending = None
        self.enter('ABORT', reason)

    def new_request(self):
        now = self.now()
        if (self.attempts >= self.p('max_recognition_attempts') or
                now - self.observation_started >= self.p('observation_total_timeout')):
            self.abort('Observation attempts or total time exhausted')
            return
        self.attempts += 1
        self.request = dict(request_id=str(uuid.uuid4()), purpose=PURPOSE[self.state],
                            requested_stamp_ns=self.wall_ns())
        self.request_started = now
        self.last_request_send = -math.inf
        self.send_request()

    def send_request(self):
        self.requests.publish(String(data=json.dumps(self.request)))
        self.last_request_send = self.now()

    def on_camera(self, message):
        if self.state not in PURPOSE or self.request is None:
            return
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict) or data.get('request_id') != self.request['request_id']:
                return
            source = data['source_id']
            if not isinstance(source, str) or not source:
                return
            if self.source_id is not None and source != self.source_id:
                self.abort('Vision source changed; restart at home')
                return
            if self.source_id is None:
                self.source_id = source
            if data.get('valid') is not True:
                self.request = None
                return
            stamp, frame_id = data['capture_stamp_ns'], data['frame_id']
            if (isinstance(stamp, bool) or not isinstance(stamp, int) or
                    stamp <= self.request['requested_stamp_ns'] or stamp > self.wall_ns() + 1000000000):
                return
            if isinstance(frame_id, bool) or not isinstance(frame_id, int) or frame_id < 0:
                return
            z, y = data['range_m'], data['offset_m']
            if (any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                    for v in (z, y)) or z <= 0):
                self.request = None
                return
            self.observation = (float(z), float(y))
            self.request = None
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    def goal(self, message):
        if self.state not in ('INITIALIZING', 'READY', 'DONE',
                              'VERIFY_SETTLE', 'WAIT_VERIFY_IMAGE'):
            self.get_logger().warning('Goal rejected in {}: {}'.format(self.state, self.reason))
            return
        if message.header.frame_id not in ('odom', 'home'):
            self.get_logger().warning('Goal rejected: use home fixed frame')
            return
        point = message.pose.pose.position if hasattr(message.pose, 'pose') else message.pose.position
        if not all(math.isfinite(v) for v in (point.x, point.y)) or math.hypot(point.x, point.y) > self.p('max_goal_distance'):
            self.get_logger().warning('Goal rejected: invalid or too distant')
            return
        self.pending = (point.x, point.y)
        if self.state in ('VERIFY_SETTLE', 'WAIT_VERIFY_IMAGE'):
            self.get_logger().info('Next goal queued until final verification succeeds')
        elif self.ref is not None:
            self.enter('WAIT_OUTBOUND_IMAGE', 'Goal accepted; waiting for new image')

    def command(self, message):
        if message.data.strip().lower() == 'stop':
            self.abort('Stopped by user')

    def task_done(self, request, response):
        if self.state != 'WAIT':
            response.success = False
            response.message = 'Return rejected: current state is ' + self.state
            return response
        self.enter('WAIT_RETURN_IMAGE', 'Task completed; waiting for new image')
        response.success = True
        response.message = 'Return request accepted; waiting for image'
        return response

    def start_motion(self, velocity, duration, state, reason):
        if not math.isfinite(duration) or duration < 0:
            self.abort('Invalid motion duration')
            return
        self.velocity, self.duration, self.leg_started = velocity, duration, None
        self.enter(state, reason)

    def accept_observation(self):
        value, self.observation = self.observation, None
        if self.state == 'INITIALIZING':
            self.ref = value
            self.enter('READY' if self.pending is None else 'WAIT_OUTBOUND_IMAGE',
                       'Startup reference locked')
        elif self.state == 'WAIT_OUTBOUND_IMAGE':
            delta = correction(self.ref, value)
            displacement = tuple(a + b for a, b in zip(self.pending, delta))
            self.pending = None
            duration = math.hypot(*displacement) / self.p('travel_speed')
            if duration > self.p('max_leg_seconds'):
                self.enter('READY',
                           'Goal rejected: travel duration {:.2f}s exceeds max_leg_seconds {:.2f}s'.format(
                               duration, self.p('max_leg_seconds')))
            else:
                velocity = tuple(v / duration for v in displacement) if duration else (0., 0.)
                self.start_motion(velocity, duration, 'OUTBOUND', 'Open-loop travel')
        elif self.state == 'WAIT_RETURN_IMAGE':
            self.start_motion(tuple(-v for v in self.outbound_velocity), self.outbound_duration,
                              'RETURN', 'Reverse recorded travel')
        elif self.state == 'WAIT_CORRECTION_IMAGE':
            error = correction(self.ref, value)
            distance = math.hypot(*error)
            self.correction_xy = error
            if distance > self.p('max_correction_distance'):
                self.abort('Correction distance exceeds limit')
            elif distance <= self.p('camera_tolerance'):
                self.correction_passes_completed += 1
                if self.correction_passes_completed < 2:
                    self.enter('SETTLE', 'Within tolerance; checking second correction')
                else:
                    self.enter('VERIFY_SETTLE', 'Both correction checks complete')
            else:
                duration = distance / self.p('correction_speed')
                if duration > self.p('max_correction_move_seconds'):
                    self.abort('Correction duration exceeds limit')
                else:
                    self.start_motion(tuple(v / duration for v in error), duration,
                                      'CORRECT_MOVE', 'Fixed correction')
        elif self.state == 'WAIT_VERIFY_IMAGE':
            self.verify_error_m = math.hypot(*correction(self.ref, value))
            if self.verify_error_m <= self.p('camera_tolerance'):
                self.enter('DONE', 'Final image within tolerance')
                if self.pending is not None:
                    self.enter('WAIT_OUTBOUND_IMAGE',
                               'Queued goal accepted; waiting for new image')
            else:
                self.abort('Final image outside tolerance')

    def tick(self):
        try:
            self._tick()
        except Exception as exc:
            self.abort('Timer error: ' + str(exc))
            self.get_logger().error(self.reason)

    def _tick(self):
        now, wall = self.now(), self.wall_ns()
        previous_mono, previous_wall = self.last_clock
        self.last_clock = (now, wall)
        if abs((wall - previous_wall) / 1e9 - (now - previous_mono)) > 1.:
            self.abort('System clock changed')
        velocity = (0., 0.)
        elapsed = now - self.started
        if self.state in PURPOSE:
            if self.observation is not None:
                self.accept_observation()
            elif now - self.observation_started >= self.p('observation_total_timeout'):
                self.abort('Observation total timeout')
            elif elapsed >= self.p('settle_seconds'):
                if self.request is None:
                    self.new_request()
                elif now - self.request_started >= self.p('recognition_timeout'):
                    self.request = None
                    self.new_request()
                elif now - self.last_request_send >= 1.:
                    self.send_request()
        elif self.state in ('OUTBOUND', 'RETURN', 'CORRECT_MOVE'):
            if self.leg_started is None:
                if self.duration == 0:
                    self.finish_motion()
                else:
                    self.leg_started = now
                    velocity = self.velocity
            elif now - self.leg_started >= self.duration:
                self.finish_motion()
            else:
                velocity = self.velocity
        elif self.state == 'WAIT' and self.p('auto_return') and elapsed >= self.p('wait_seconds'):
            self.enter('WAIT_RETURN_IMAGE', 'Automatic return; waiting for image')
        elif self.state == 'SETTLE' and elapsed >= self.p('settle_seconds'):
            self.enter('WAIT_CORRECTION_IMAGE', 'Waiting for correction image')
        elif self.state == 'VERIFY_SETTLE' and elapsed >= self.p('settle_seconds'):
            self.enter('WAIT_VERIFY_IMAGE', 'Waiting for verification image')
        command = Twist()
        command.linear.x, command.linear.y = velocity
        self.pub.publish(command)
        self.status.publish(String(data=json.dumps(dict(
            state=self.state, reason=self.reason, pending_goal=self.pending,
            reference=self.ref, source_id=self.source_id, request=self.request,
            attempts=self.attempts,
            correction_passes_completed=self.correction_passes_completed,
            correction_xy_m=getattr(self, 'correction_xy', None),
            verify_error_m=getattr(self, 'verify_error_m', None),
            travel_duration_s=getattr(self, 'outbound_duration', None)))))

    def finish_motion(self):
        self.stop()
        if self.state == 'OUTBOUND':
            self.outbound_velocity, self.outbound_duration = self.velocity, self.duration
            self.enter('WAIT', 'Waiting for /mission/task_done service')
        elif self.state == 'RETURN':
            self.correction_passes_completed = 0
            self.enter('SETTLE', 'Return command finished')
        else:
            self.correction_passes_completed += 1
            if self.correction_passes_completed < 2:
                self.enter('SETTLE', 'First correction finished')
            else:
                self.enter('VERIFY_SETTLE', 'Second correction finished')


def main():
    rclpy.init()
    node = None
    try:
        node = Mission()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                if rclpy.ok():
                    node.stop()
            except KeyboardInterrupt:
                pass
            finally:
                try:
                    node.destroy_node()
                except KeyboardInterrupt:
                    pass
        try:
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass
