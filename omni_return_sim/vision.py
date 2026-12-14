"""Request-driven simulator vision: only a frame arriving after a request is used."""
import json
import math
import threading
import time
import uuid

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .math_core import estimate


class Vision(Node):
    def __init__(self):
        super().__init__('pillar_image_estimator')
        cv2.setNumThreads(1)
        for key, value in dict(pillar_spacing=.66, focal_length_px=700.,
                               capture_request_topic='/florence2/capture_request',
                               estimate_topic='/florence2/estimate').items():
            self.declare_parameter(key, value)
        self.pub = self.create_publisher(String, self.get_parameter('estimate_topic').value, 10)
        self.create_subscription(String, self.get_parameter('capture_request_topic').value,
                                 self.request, 10)
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)
        self.source_id = str(uuid.uuid4())
        self.frame_id = 0
        self.pending = None
        self.active_id = None
        self.cache = {}
        self.seen_ids = set()
        self.lock = threading.Lock()
        self.worker = None
        self.closed = False

    def publish_result(self, result):
        if not self.closed:
            self.pub.publish(String(data=json.dumps(result, allow_nan=False)))

    def request(self, message):
        try:
            data = json.loads(message.data)
            request_id = data['request_id']
            stamp = data['requested_stamp_ns']
            if (not isinstance(request_id, str) or not request_id or
                    data.get('purpose') not in ('reference', 'outbound', 'return', 'correction', 'verify') or
                    isinstance(stamp, bool) or not isinstance(stamp, int) or
                    abs(time.time_ns() - stamp) > 90000000000):
                return
        except (ValueError, TypeError, KeyError):
            return
        with self.lock:
            if request_id in self.cache:
                result = self.cache[request_id]
            elif request_id == self.active_id or (self.pending and request_id == self.pending['request_id']):
                return
            elif request_id in self.seen_ids:
                return
            else:
                self.pending = data
                self.seen_ids.add(request_id)
                result = None
        if result is not None:
            self.publish_result(result)

    def image(self, message):
        received_ns = time.time_ns()
        with self.lock:
            if self.closed or self.pending is None or self.active_id is not None:
                return
            request = self.pending
            if received_ns <= request['requested_stamp_ns']:
                return
            frame_stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if frame_stamp <= request['requested_stamp_ns']:
                return
            self.pending = None
            self.active_id = request['request_id']
            self.frame_id += 1
            frame_id = self.frame_id
        # Copy while the callback owns the image message. Inference runs in one worker.
        frame = bytes(message.data)
        self.worker = threading.Thread(target=self.infer,
                                       args=(request, frame_id, received_ns,
                                             message.encoding, message.width, message.height, message.step, frame),
                                       daemon=True)
        self.worker.start()

    def infer(self, request, frame_id, stamp, encoding, width, height, step, frame):
        start = time.monotonic()
        result = dict(request_id=request['request_id'], source_id=self.source_id,
                      frame_id=frame_id, capture_stamp_ns=stamp, valid=False)
        try:
            if encoding not in ('bgr8', 'rgb8') or step < width * 3 or width <= 0 or height <= 0:
                raise ValueError('unsupported image format')
            image = np.frombuffer(frame, np.uint8).reshape(height, step)[:, :width * 3].reshape(height, width, 3)
            if encoding == 'rgb8':
                image = image[:, :, ::-1].copy()
            detection = estimate(image, self.get_parameter('pillar_spacing').value,
                                 self.get_parameter('focal_length_px').value)
            if detection is None or not all(math.isfinite(v) for v in detection):
                raise ValueError('no valid pillars')
            result.update(valid=True, range_m=detection[0], offset_px=detection[1],
                          offset_m=detection[2])
        except Exception as exc:
            result['reason'] = str(exc)
        result['inference_time_s'] = time.monotonic() - start
        with self.lock:
            self.cache[request['request_id']] = result
            if len(self.cache) > 32:
                self.cache.pop(next(iter(self.cache)))
            self.active_id = None
        self.publish_result(result)

    def destroy_node(self):
        self.closed = True
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=2.)
        return super().destroy_node()


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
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
