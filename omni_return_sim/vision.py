import json
import numpy as np
import cv2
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
        self.declare_parameter('pillar_spacing',.66); self.declare_parameter('focal_length_px',700.)
        self.pub=self.create_publisher(String,'/camera/estimate',10)
        self.create_subscription(Image,'/camera/image_raw',self.image,qos_profile_sensor_data)
    def image(self,m):
        result=None
        if m.encoding in ('bgr8','rgb8') and m.step>=m.width*3:
            try:
                img=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
                if m.encoding=='rgb8': img=img[:,:,::-1].copy()
                result=estimate(img,self.get_parameter('pillar_spacing').value,self.get_parameter('focal_length_px').value)
            except (ValueError,TypeError): pass
        data={'valid':result is not None}
        if result is not None: data.update(zip(('range_m','offset_px','offset_m'),result))
        self.pub.publish(String(data=json.dumps(data)))

def main():
    rclpy.init(); n=Vision()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.try_shutdown()
