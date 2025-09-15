import numpy as np
import rclpy
import rclpy.node
from sensor_msgs.msg import Imu, MagneticField
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Vector3

UNIT_SCALE = Vector3(x=1.0,y=1.0,z=1.0)
RED = ColorRGBA(r=1.0,g=0.0,b=0.0,a=1.0)
GREEN = ColorRGBA(r=0.0,g=1.0,b=0.0,a=1.0)
class ScaledArrows(rclpy.node.Node):
    def __init__(self):
        super().__init__("arrow_scale")
        self.declare_parameter("scale", 1e6)
        self.scale = self.get_parameter("scale").value
        self.mag_sub = self.create_subscription(MagneticField, "mag_raw", self.mag_callback, 5)
        self.imu_sub = self.create_subscription(Imu, "imu_raw", self.imu_callback, 5)
        self.pub = self.create_publisher(Marker, "marker", 5)

    def mag_callback(self, mag: MagneticField):
        marker = Marker(header = mag.header, ns="cal", id=0, type=1, color = RED, scale = UNIT_SCALE) # red cube
        marker.pose.position.x = mag.magnetic_field.x * self.scale
        marker.pose.position.y = mag.magnetic_field.y * self.scale
        marker.pose.position.z = mag.magnetic_field.z * self.scale
        self.pub.publish(marker)

    def imu_callback(self, imu: Imu):
        marker = Marker(header = imu.header, ns="cal", id=1, type=2, color = GREEN, scale = UNIT_SCALE) # green sphere
        marker.pose.position = imu.linear_acceleration
        self.pub.publish(marker)

def main():
    rclpy.init()
    rclpy.spin(ScaledArrows())
