import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2


class CloudScale:
    def __init__(self):
        self.scale = rospy.get_param("~scale",1e6)
        self.sub = node.create_subscription(PointCloud2, "in", self.callback, queue_size=5)
        self.pub = node.create_publisher(PointCloud2, queue_size=5, "out")

    def callback(self, cloud:PointCloud2):
        nums = np.frombuffer(cloud.data, dtype=np.float32)
        nums = nums*self.scale
        cloud.data = nums.tobytes()
        self.pub.publish(cloud)

if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node("cloud_scale")
    CloudScale()
    rospy.spin()
