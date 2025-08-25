import numpy as np
import yaml
import os

import rclpy
import rclpy.node
from mag_cal import Sensor
from scipy.spatial import KDTree
from sensor_msgs.msg import PointCloud2, Imu, MagneticField
from std_srvs.srv import Trigger, Trigger_Response, Trigger_Request
from mimu_calibrate.utils import create_cloud_xyz32, vector_as_list

ROLLING_BUF_SIZE = 25


class CalibrateNode(rclpy.node.Node):

    def __init__(self):
        super().__init__('calibrate')
        self.cal_pub = self.create_publisher(PointCloud2, "calibrated_magnetic_points", 5)
        self.subs = [
            self.create_subscription(PointCloud2, "all_magnetic_points", self.all_mag_cb, 5),
            self.create_subscription(PointCloud2, "paired_magnetic_points", self.paired_mag_cb, 5),
            self.create_subscription(PointCloud2, "paired_accel_points", self.paired_accel_cb, 5),
        ]
        self.cal_svr = self.create_service(Trigger, "calibrate", self.handle_calibrate)
        self.all_mag_cloud = np.empty((0,3))
        self.paired_mag_cloud = np.empty((0,3))
        self.paired_accel_cloud = np.empty((0,3))
        self.declare_parameter('mag_axes', "+X+Y+Z")
        self.declare_parameter('gyro_axes', "+X+Y+Z")
        self.declare_parameter('accel_axes', "+X+Y+Z")
        self.declare_parameter('cal_file', "")

    def all_mag_cb(self, mag_data: PointCloud2):
        self.all_mag_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    def paired_mag_cb(self, mag_data: PointCloud2):
        self.paired_mag_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    def paired_accel_cb(self, mag_data: PointCloud2):
        self.paired_accel_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    @staticmethod
    def log_gravs(data, desc:str):
        strengths = np.linalg.norm(data, axis=1)
        mean = np.mean(strengths)
        std = np.std(strengths)
        rospy.loginfo(f"{desc} Strengths: {strengths}")
        rospy.loginfo(f"{desc} Mean: {mean}")
        rospy.loginfo(f"{desc} std: {std}")


    def handle_calibrate(self, req: Trigger_Request, response: Trigger_Response):
        print("handle_calibrate called")
        mag_sensor = Sensor(axes=self.get_parameter("mag_axes"))
        mag_result = mag_sensor.fit_ellipsoid(self.all_mag_cloud) # convert back to Tesla from microtesla
        accel_sensor = Sensor(axes=self.get_parameter("accel_axes"))
        gyro_axes = self.get_parameter("gyro_axes")
        accel_results = accel_sensor.fit_ellipsoid(self.paired_accel_cloud)
        
        # scale sensor back to tesla units
        gain = np.mean(np.linalg.norm(mag_sensor.transform, axis=0))
        mag_sensor.transform /= gain
        self.log_gravs(self.paired_accel_cloud,"Raw")
        gain = np.mean(np.linalg.norm(accel_sensor.transform, axis=0))
        accel_sensor.transform /= gain
        self.log_gravs(accel_sensor.apply(self.paired_accel_cloud),"Calibrated")
        gravity_strengths = np.linalg.norm(accel_sensor.apply(self.paired_accel_cloud), axis=1)
        accel_sensor.transform *= 9.81 / np.mean(gravity_strengths)
        self.log_gravs(accel_sensor.apply(self.paired_accel_cloud),"standardised")
        calibrated_points = mag_sensor.apply(self.all_mag_cloud)
        self.cal_pub.publish(create_cloud_xyz32(calibrated_points * 1e6, self.get_clock().now()))
        output = {"calibration": {
            "magnetic": {"sensor": mag_sensor.as_dict()},
            "accel": {"sensor": accel_sensor_as_dict()},
            "gyro": {"axes": gyro_axes}
            }}
        fname = self.get_parameter("cal_file")
        if not fname:
            fname = os.environ['HOME']+'/.ros/calibration.yaml'
        with open(cal_fname,"w") as f:
            yaml.dump(output,f)
        response.success = True
        response.message = "Calibration completed"
        return response

def main():
    rclpy.init()
    rclpy.spin(CalibrateNode())
