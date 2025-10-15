import numpy as np
import yaml
import os
from typing import Optional

import rclpy
import rclpy.node
from mag_cal import Sensor
from scipy.spatial import KDTree
from sensor_msgs.msg import PointCloud2, Imu, MagneticField
from std_msgs.msg import Header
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
        self.mag_cal_svr = self.create_service(Trigger, "calibrate_mag", self.calibrate_mag)
        self.accel_cal_svr = self.create_service(Trigger, "calibrate_accel", self.calibrate_accel)
        self.all_mag_cloud = np.empty((0,3))
        self.paired_mag_cloud = np.empty((0,3))
        self.paired_accel_cloud = np.empty((0,3))
        self.declare_parameter('mag_axes', "+X+Y+Z")
        self.declare_parameter('gyro_axes', "+X+Y+Z")
        self.declare_parameter('accel_axes', "+X+Y+Z")
        self.declare_parameter('cal_file', "") 
        self.last_header: Optional[Header] = None

    def all_mag_cb(self, mag_data: PointCloud2):
        self.last_header = mag_data.header
        self.all_mag_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    def paired_mag_cb(self, mag_data: PointCloud2):
        self.paired_mag_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    def paired_accel_cb(self, mag_data: PointCloud2):
        self.paired_accel_cloud= np.frombuffer(mag_data.data, dtype=np.float32).reshape((-1,3))

    def log_gravs(self, data, desc:str):
        strengths = np.linalg.norm(data, axis=1)
        mean = np.mean(strengths)
        std = np.std(strengths)        
        self.get_logger().info(f"{desc} Strengths: {strengths}")
        self.get_logger().info(f"{desc} Mean: {mean}")
        self.get_logger().info(f"{desc} std: {std}")

    def read_cal_data(self):
        fname = self.get_parameter("cal_file").value
        if not fname:
            fname = os.environ['HOME']+'/.ros/imu_calibration.yaml'
        try:
            with open(fname,"r") as f:
                cal_data = yaml.safe_load(f)
        except IOError:
            cal_data = {}
        return cal_data

    def write_cal_data(self, output):
        fname = self.get_parameter("cal_file").value
        if not fname:
            fname = os.environ['HOME']+'/.ros/imu_calibration.yaml'
        with open(fname,"w") as f:
            yaml.dump(output,f)
        
    @staticmethod
    def set_nested(d, keys, value):
        """
        set d[keys[0]][keys[1]...[keysN] to value
        """
        for key in keys[:-1]:
            d = d.setdefault(key, {})
        d[keys[-1]] = value
        
    def calibrate_mag(self, req: Trigger_Request, response: Trigger_Response):
        cal_data = self.read_cal_data()
        mag_sensor = Sensor(axes=self.get_parameter("mag_axes").value)
        mag_result = mag_sensor.fit_ellipsoid(self.all_mag_cloud) # convert back to Tesla from microtesla
        gain = np.mean(np.linalg.norm(mag_sensor.transform, axis=0))
        mag_sensor.transform /= gain
        calibrated_points = mag_sensor.apply(self.all_mag_cloud)
        self.cal_pub.publish(create_cloud_xyz32(calibrated_points * 1e6, self.last_header))
        self.set_nested(cal_data, ['calibration','magnetic','sensor'], mag_sensor.as_dict())
        self.write_cal_data(cal_data)
        response.success = True
        response.message = "Magnetometer calibration completed"
        return response
        
    def calibrate_accel(self, req: Trigger_Request, response: Trigger_Response):
        cal_data = self.read_cal_data()
        accel_sensor = Sensor(axes=self.get_parameter("accel_axes").value)
        gyro_axes = self.get_parameter("gyro_axes").value
        accel_results = accel_sensor.fit_ellipsoid(self.paired_accel_cloud)
        
        # scale sensor back to tesla units
        self.log_gravs(self.paired_accel_cloud,"Raw")
        gain = np.mean(np.linalg.norm(accel_sensor.transform, axis=0))
        accel_sensor.transform /= gain
        self.log_gravs(accel_sensor.apply(self.paired_accel_cloud),"Calibrated")
        gravity_strengths = np.linalg.norm(accel_sensor.apply(self.paired_accel_cloud), axis=1)
        accel_sensor.transform *= 9.81 / np.mean(gravity_strengths)
        self.log_gravs(accel_sensor.apply(self.paired_accel_cloud),"standardised")
        self.set_nested(cal_data, ['calibration','accel','sensor'], accel_sensor.as_dict())
        self.set_nested(cal_data, ['calibration','gyro','axes'], gyro_axes)
        self.write_cal_data(cal_data)
        response.success = True
        response.message = "Accelerometer calibration completed"
        return response

def main():
    rclpy.init()
    rclpy.spin(CalibrateNode())
