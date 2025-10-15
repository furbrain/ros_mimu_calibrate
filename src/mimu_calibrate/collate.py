from collections import deque
from typing import Optional

import numpy as np

import rclpy
import rclpy.node
from scipy.spatial import KDTree
from sensor_msgs.msg import PointCloud2, Imu, MagneticField
from std_msgs.msg import Header
from std_srvs.srv import Trigger, Trigger_Response, Trigger_Request
from mimu_calibrate.utils import create_cloud_xyz32, vector_as_list
import message_filters

class MovementDetector:
    NUM_READINGS = 15
    MAX_READINGS = np.array([6*1e-6]*3 + [1.0]*3 + [0.1]*3)
    def __init__(self):
        self.index = 0
        self.matrix = np.zeros((self.NUM_READINGS, 9))
        self.full = False

    def add(self, values):
        self.matrix[self.index] = values
        self.index += 1
        std = np.std(self.matrix, axis=0)
        if self.index >= self.NUM_READINGS:
            self.full = True
            self.index = 0
        return (std > self.MAX_READINGS).any()

class UniqueCloud:
    def __init__(self, proximity: float, pub_name: str, node: rclpy.node.Node):
        self.proximity = proximity
        self.points = []
        self.tree = None
        self.pub = node.create_publisher(PointCloud2, pub_name, 5)

    def add_point(self, point):
        self.points.append(point)
        if self.proximity != 0:
            self.tree = KDTree(self.points)

    def novel(self, point):
        if self.proximity==0 or self.tree is None:
            return True
        d, i = self.tree.query(point, distance_upper_bound=self.proximity)
        return d > self.proximity

    def publish(self, header: Header):
        cloud = create_cloud_xyz32(np.array(self.points), header)
        self.pub.publish(cloud)
        
    def reset(self):
        self.points = []
        self.tree = None

class CollateNode(rclpy.node.Node):
    SAMPLE_INTERVAL = rclpy.time.Duration(seconds=0.1)
    SAMPLE_INTERVALx2 = rclpy.time.Duration(seconds=0.2) # because Duration has neither add nor multiply
    def __init__(self):
        super().__init__("collate")
        self.declare_parameter("proximity", 5e-6)
        self.proximity = self.get_parameter("proximity").value
        self.mag_sub = self.create_subscription(MagneticField, "magnetic_raw", self.mag_callback, 5)
        self.paired_sub = message_filters.ApproximateTimeSynchronizer(
            (message_filters.Subscriber(self, Imu, "imu_raw"),
            message_filters.Subscriber(self, MagneticField, "magnetic_raw")),
            queue_size=10, slop=0.1)
        self.paired_sub.registerCallback(self.paired_callback)
        self.all_mag_cloud = UniqueCloud(proximity=self.proximity, pub_name="~/all_magnetic_points", node=self)
        self.paired_mag_cloud = UniqueCloud(proximity=self.proximity, pub_name="~/paired_magnetic_points", node=self)
        self.paired_accel_cloud = UniqueCloud(proximity=1, pub_name="~/paired_accel_points", node=self)
        self.reset_service = self.create_service(Trigger, "reset", self.reset)
        self.last_ts = self.get_clock().now()
        self.movement_detector = MovementDetector()

    def mag_callback(self, mag_data: MagneticField):
        point = vector_as_list(mag_data.magnetic_field)
        if self.all_mag_cloud.novel(point):
            self.all_mag_cloud.add_point(point)
        self.all_mag_cloud.publish(mag_data.header)

    def paired_callback(self, imu_data: Imu, magnetic_data: MagneticField):
        stamp = rclpy.time.Time.from_msg(imu_data.header.stamp)
        self.get_logger().debug(f"got paired data: {stamp}")
        if self.last_ts + self.SAMPLE_INTERVAL < stamp:
            self.get_logger().debug("new data")
            if self.last_ts + self.SAMPLE_INTERVALx2 < stamp:
                self.last_ts = stamp
            else:
                self.last_ts += self.SAMPLE_INTERVAL
            mag = vector_as_list(magnetic_data.magnetic_field)
            accel = vector_as_list(imu_data.linear_acceleration)
            gyro = vector_as_list(imu_data.angular_velocity)
            movement = self.movement_detector.add(mag + accel + gyro)
            if not movement:
                if self.paired_mag_cloud.novel(mag) and self.paired_accel_cloud.novel(accel):
                    self.paired_mag_cloud.add_point(mag)
                    self.paired_accel_cloud.add_point(accel)
            self.paired_mag_cloud.publish(imu_data.header)
            self.paired_accel_cloud.publish(imu_data.header)
            
    def reset(self, req: Trigger_Request, response: Trigger_Response):
        self.all_mag_cloud.reset()
        self.paired_mag_cloud.reset()
        self.paired_accel_cloud.reset()
        response.success = True
        response.message = "Calibration sample reset"
        return response

def main():
    rclpy.init()
    rclpy.spin(CollateNode())
