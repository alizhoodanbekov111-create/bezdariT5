"""Per-frame detection on all five public RGB streams. Never accumulate IDs."""
import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS=('/camera','/camera_chin','/camera_left','/camera_right','/camera_rearDown')

from aruco_core import Detector

class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        cv2.setNumThreads(1)
        self.detector=Detector(); self.bridge=CvBridge()
        self.pub=self.create_publisher(String,'/aruco/detections',10)
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        self.subs=[self.create_subscription(Image,p+'/image_raw',self.image,qos) for p in CAMERAS]

    def image(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        now=self.get_clock().now().nanoseconds*1e-9
        if now>0 and (now-stamp>.25 or stamp-now>.15): return
        try:
            rgb=self.bridge.imgmsg_to_cv2(msg,desired_encoding='rgb8')
            gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            ids=self.detector.detect(gray)
        except (ValueError,cv2.error,RuntimeError) as e:
            self.get_logger().warning(str(e)); return
        # Publication directly on detection is allowed by section 7.4.
        # No cached cross-camera union; IDs refer only to this current frame.
        if ids:
            out=String(); out.data=json.dumps({'ids':ids},separators=(',',':'))
            self.pub.publish(out)

def main():
    rclpy.init(); node=ArucoNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__': main()
