from itertools import chain

import numpy as np
import yaml
import os

import rclpy
import rclpy.time
from mag_cal import Sensor, Axes
from sensor_msgs.msg import MagneticField, Imu
from mimu_calibrate.utils import vector_as_list, list_as_vector

def sensor_from_dct(dct: dict):
    dct['field_avg'] = None
    dct['field_std'] = None
    return Sensor.from_dict(dct)

def flatten(lst: list):
    return list(chain.from_iterable(lst))


### DELIBERATE DECISION NOT TO USE NODE CLASS OVERRIDE

class RectifyMagNode:
    def __init__(self, node, sensor_data: dict):
        self.pub = node.create_publisher(MagneticField, "magnetic_rect", 5)
        self.mag_sub = node.create_subscription(MagneticField, "magnetic_raw", self.mag_callback, 5)
        self.sensor = sensor_from_dct(sensor_data["calibration"]["magnetic"]["sensor"])
        self.mag_cov = sensor_data["calibration"]["magnetic"].get("cov", [0]*9)
        self.time_offset = rclpy.time.Duration(seconds = sensor_data["calibration"].get("time_offset",0))

    def mag_callback(self, point: MagneticField):
        header = point.header
        header.stamp += self.time_offset
        rect_point = self.sensor.apply(np.array(vector_as_list(point.magnetic_field)))
        self.pub.publish(header=header,
                         magnetic_field = list_as_vector(rect_point),
                         magnetic_field_covariance = self.mag_cov)

class RectifyImuNode:
    def __init__(self, node, sensor_data: dict):
        self.pub = node.create_publisher(Imu, "imu_rect", 5)
        self.mag_sub = node.create_subscription(Imu, "imu_raw", self.mag_callback, 5)
        self.time_offset = rclpy.time.Duration(seconds = sensor_data["calibration"].get("time_offset",0))
        self.accel_sensor = sensor_from_dct(sensor_data["calibration"]["accel"]["sensor"])
        self.accel_cov = sensor_data["calibration"]["accel"].get("cov", [0]*9)
        self.gyro_cov = sensor_data["calibration"]["gyro"].get("cov", [0]*9)
        self.gyro_axes = sensor_data["calibration"]["gyro"].get("axes", "+X+Y+Z")

    def mag_callback(self, point: Imu):
        header = point.header
        header.stamp += self.time_offset
        rect_point = self.accel_sensor.apply(np.array(vector_as_list(point.linear_acceleration)))
        rect_gyro = (np.array(vector_as_list(point.angular_velocity)) - self.gyro_bias)
        rect_gyro = self.gyro_axes.fix_axes(rect_gyro)
        self.pub.publish(header=header,
                         linear_acceleration = list_as_vector(rect_point),
                         linear_acceleration_covariance = self.accel_cov,
                         angular_velocity = list_as_vector(rect_gyro),
                         angular_velocity_covariance = self.gyro_cov)

def main():
    rclpy.init()
    node = rclpy.create_node("mimu_rect")
    node.declare_parameter('cal_file', "")
    fname = node.get_parameter("cal_file").get_parameter_value().string_value
    if not fname:
        fname = os.environ['HOME']+'/.ros/calibration.yaml'
    with open(fname,"r") as f:
        cal_data = yaml.safe_load(f)
    mag_node = RectifyMagNode(node, cal_data)
    imu_node = RectifyImuNode(node, cal_data)
    rclpy.spin(node)
