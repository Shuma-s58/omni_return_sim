"""Deterministic state-machine tests without a ROS daemon or model."""
import importlib.util
import json
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS

import pytest


@pytest.fixture
def harness(monkeypatch):
    class Pub:
        def __init__(self):
            self.messages = []
        def publish(self, message):
            self.messages.append(message)
        @property
        def last(self):
            return self.messages[-1]
    class Node:
        def __init__(self, name):
            self.params = {}
            self.publishers = {}
            self.subscriptions = {}
        def declare_parameter(self, key, value):
            self.params[key] = value
        def get_parameter(self, key):
            return NS(value=self.params[key])
        def create_publisher(self, kind, topic, qos):
            self.publishers[topic] = Pub()
            return self.publishers[topic]
        def create_subscription(self, kind, topic, callback, qos):
            self.subscriptions[topic] = callback
        def create_service(self, kind, topic, callback):
            return NS(callback=callback)
        def create_timer(self, period, callback):
            pass
        def get_logger(self):
            return NS(info=lambda *a: None, warning=lambda *a: None, error=lambda *a: None)
    class Twist:
        def __init__(self):
            self.linear = NS(x=0., y=0.)
    class String:
        def __init__(self, data=''):
            self.data = data
    modules = {'rclpy': {}, 'rclpy.node': {'Node': Node}, 'geometry_msgs': {},
               'geometry_msgs.msg': {'Twist': Twist, 'PoseStamped': object,
                                     'PoseWithCovarianceStamped': object},
               'std_msgs': {}, 'std_msgs.msg': {'String': String},
               'std_srvs': {}, 'std_srvs.srv': {'Trigger': object}}
    for name, attributes in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location(
        'omni_return_sim.mission_test',
        Path(__file__).parents[1] / 'omni_return_sim/mission.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = [0.]
    monkeypatch.setattr(module.Mission, 'now', lambda self: clock[0])
    monkeypatch.setattr(module.Mission, 'wall_ns',
                        lambda self: 1797219000000000000 + int(clock[0] * 1e9))
    mission = module.Mission()
    def tick(seconds=.05):
        clock[0] += seconds
        mission.tick()
    def request():
        return json.loads(mission.requests.last.data)
    def reply(z=3., y=0., valid=True, source='session-a', request_id=None,
              stamp=None, **extra):
        current = request()
        data = dict(request_id=request_id or current['request_id'],
                    source_id=source, valid=valid,
                    capture_stamp_ns=stamp if stamp is not None else mission.wall_ns() + 1,
                    frame_id=1, range_m=z, offset_m=y)
        data.update(extra)
        mission.on_camera(String(json.dumps(data)))
    return mission, tick, request, reply, clock, String


def wait_request(mission, tick):
    for _ in range(30):
        if mission.request is not None:
            return
        tick()
    assert mission.request is not None


def stopped(mission):
    assert mission.pub.last.linear.x == mission.pub.last.linear.y == 0


def ready(harness):
    mission, tick, request, reply, clock, String = harness
    wait_request(mission, tick)
    stopped(mission)
    reply()
    tick()
    assert mission.state == 'READY'
    return mission, tick, request, reply, clock, String


def goal(mission, x, y):
    mission.goal(NS(header=NS(frame_id='home'), pose=NS(position=NS(x=x, y=y))))


def test_waits_for_each_image_and_fixed_correction(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    reference = mission.ref
    goal(mission, .2, 0.)
    wait_request(mission, tick)
    for _ in range(100):
        tick()
        stopped(mission)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'OUTBOUND'
    tick()
    assert mission.pub.last.linear.x > 0
    for _ in range(50):
        tick()
        if mission.state == 'WAIT':
            break
    assert mission.state == 'WAIT'
    stopped(mission)
    response = mission.task_done(None, NS())
    assert response.success and mission.state == 'WAIT_RETURN_IMAGE'
    wait_request(mission, tick)
    stopped(mission)
    reply()
    tick()
    assert mission.state == 'RETURN'
    tick()
    assert mission.pub.last.linear.x < 0
    for _ in range(50):
        tick()
        if mission.state == 'SETTLE':
            break
    wait_request(mission, tick)
    assert mission.state == 'WAIT_CORRECTION_IMAGE'
    stopped(mission)
    reply(z=2.85, y=.10)
    tick()
    assert mission.state == 'CORRECT_MOVE'
    assert mission.ref == reference
    assert math.isclose(mission.duration, math.hypot(.15, .10) / .05)
    tick()
    velocity = (mission.pub.last.linear.x, mission.pub.last.linear.y)
    assert velocity[0] < 0 and velocity[1] < 0
    for _ in range(20):
        tick()
        assert (mission.pub.last.linear.x, mission.pub.last.linear.y) == velocity
    for _ in range(100):
        tick()
        if mission.state == 'SETTLE':
            break
    assert mission.correction_passes_completed == 1
    assert mission.state == 'SETTLE'
    stopped(mission)
    wait_request(mission, tick)
    second_request = request()['request_id']
    assert mission.state == 'WAIT_CORRECTION_IMAGE'
    stopped(mission)
    reply(z=2.96, y=.03)
    tick()
    assert mission.state == 'CORRECT_MOVE'
    tick()
    second_velocity = (mission.pub.last.linear.x, mission.pub.last.linear.y)
    assert second_velocity[0] < 0 and second_velocity[1] < 0
    for _ in range(100):
        tick()
        if mission.state == 'VERIFY_SETTLE':
            break
    assert mission.state == 'VERIFY_SETTLE'
    assert mission.correction_passes_completed == 2
    stopped(mission)
    wait_request(mission, tick)
    assert request()['request_id'] != second_request
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'DONE'
    stopped(mission)
    goal(mission, .1, 0.)
    assert mission.state == 'WAIT_OUTBOUND_IMAGE'
    stopped(mission)


def test_rejects_stale_invalid_and_changed_source(harness):
    mission, tick, request, reply, clock, String = harness
    wait_request(mission, tick)
    current = request()
    reply(request_id='old')
    tick()
    assert mission.state == 'INITIALIZING'
    mission.on_camera(String('{bad json'))
    reply(stamp=current['requested_stamp_ns'])
    tick()
    assert mission.state == 'INITIALIZING'
    reply(z=float('nan'))
    tick()
    stopped(mission)
    assert mission.state == 'INITIALIZING'
    tick(30.)
    assert request()['request_id'] != current['request_id']
    reply()
    tick()
    assert mission.state == 'READY'
    goal(mission, .1, 0.)
    wait_request(mission, tick)
    reply(source='session-b')
    tick()
    assert mission.state == 'ABORT'
    stopped(mission)
    mission.on_camera(String(json.dumps(dict(request_id=request()['request_id'], valid=True))))
    tick()
    assert mission.state == 'ABORT'


def test_attempt_limit_and_verification_failure(harness):
    mission, tick, request, reply, clock, String = harness
    wait_request(mission, tick)
    for _ in range(3):
        reply(valid=False)
        tick()
        if mission.state != 'ABORT':
            assert mission.request is not None
    assert mission.state == 'ABORT'
    stopped(mission)


def test_goal_limit_and_task_service(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    goal(mission, 1., 0.)
    assert mission.state == 'READY'
    assert not mission.task_done(None, NS()).success
    goal(mission, .2, 0.)
    assert mission.state == 'WAIT_OUTBOUND_IMAGE'
    assert not mission.task_done(None, NS()).success


def test_overlong_goal_is_rejected_without_latching_abort(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.params['max_leg_seconds'] = 1.0
    goal(mission, .2, 0.)
    wait_request(mission, tick)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'READY'
    assert 'travel duration' in mission.reason
    assert mission.pending is None
    stopped(mission)
    goal(mission, .1, 0.)
    wait_request(mission, tick)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'OUTBOUND'


def test_correction_limits_and_final_failure(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.enter('WAIT_CORRECTION_IMAGE')
    wait_request(mission, tick)
    reply(z=2.5)
    tick()
    assert mission.state == 'ABORT'
    stopped(mission)


def test_second_check_when_first_is_within_tolerance(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.enter('WAIT_CORRECTION_IMAGE')
    wait_request(mission, tick)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'SETTLE'
    assert mission.correction_passes_completed == 1
    stopped(mission)
    wait_request(mission, tick)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'VERIFY_SETTLE'
    assert mission.correction_passes_completed == 2
    stopped(mission)



def test_final_image_failure_does_not_recorrect(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.enter('WAIT_VERIFY_IMAGE')
    wait_request(mission, tick)
    reply(z=2.9)
    tick()
    assert mission.state == 'ABORT'
    stopped(mission)


def test_goal_queued_during_final_check_starts_after_success(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.enter('VERIFY_SETTLE')
    goal(mission, .2, 0.)
    assert mission.pending == (.2, 0.)
    assert mission.state == 'VERIFY_SETTLE'
    wait_request(mission, tick)
    assert mission.state == 'WAIT_VERIFY_IMAGE'
    stopped(mission)
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'WAIT_OUTBOUND_IMAGE'
    stopped(mission)
    wait_request(mission, tick)
    assert request()['purpose'] == 'outbound'
    reply(z=3., y=0.)
    tick()
    assert mission.state == 'OUTBOUND'


def test_queued_goal_is_discarded_if_final_check_fails(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    mission.enter('WAIT_VERIFY_IMAGE')
    goal(mission, .2, 0.)
    wait_request(mission, tick)
    reply(z=2.9)
    tick()
    assert mission.state == 'ABORT'
    assert mission.pending is None
    stopped(mission)


def test_stop_during_motion_blocks_late_response(harness):
    mission, tick, request, reply, clock, String = ready(harness)
    goal(mission, .2, 0.)
    wait_request(mission, tick)
    old_request = request()
    reply()
    tick()
    tick()
    assert mission.state == 'OUTBOUND'
    mission.command(String('stop'))
    stopped(mission)
    mission.on_camera(String(json.dumps(dict(request_id=old_request['request_id'],
                                            source_id='session-a', valid=True,
                                            capture_stamp_ns=mission.wall_ns(), frame_id=5,
                                            range_m=3., offset_m=0.))))
    tick()
    assert mission.state == 'ABORT'
    stopped(mission)
    goal(mission, .2, 0.)
    assert mission.state == 'ABORT'
