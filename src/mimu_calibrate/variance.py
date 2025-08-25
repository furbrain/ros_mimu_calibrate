import numpy as np

import rclpy
import rclpy.node
from std_srvs.srv import Trigger, Trigger_Response, Trigger_Request
from sensor_msgs.msg import Imu, MagneticField

from mimu_calibrate.utils import vector_as_list


class VarianceCalc(rclpy.node.Node):
    def __init__(self):
        super().__init__("variance")
        self.recording = False
        self.mag_data = []
        self.accel_data = []
        self.gyro_data = []

        self.imu_sub = self.create_subscription(Imu, "imu_raw", self.imu_callback, 5)
        self.mag_sub = self.create_subscription(MagneticField, "magnetic_raw", self.mag_callback, 5)

        self.start_recording_srv = self.create_service(Trigger, "start_recording", self.start_recording)
        self.get_variance_srv = self.create_service(Trigger, "get_variance", self.get_variance)

        self.declare_parameter("cal_file", "")

    def imu_callback(self, imu_data: Imu):
        if self.recording:
            self.accel_data.append(vector_as_list(imu_data.linear_acceleration))
            self.gyro_data.append(vector_as_list(imu_data.angular_velocity))

    def mag_callback(self, mag_data: MagneticField):
        if self.recording:
            self.mag_data.append(vector_as_list(mag_data.magnetic_field))

    def start_recording(self, request: Trigger_Request, response: Trigger_Response):
        self.recording = True
        self.mag_data = []
        self.accel_data = []
        self.gyro_data = []
        response.success = True
        response.message = "Recording started"
        return response

    def get_variance(self, request: Trigger_Request, response: Trigger_Response):
        self.recording = False
        mag_cov = np.cov(self.mag_data, rowvar=False)
        accel_cov = np.cov(self.accel_data, rowvar=False)
        gyro_cov = np.cov(self.gyro_data, rowvar=False)
        gyro_bias = np.mean(self.gyro_data, axis=0)
        fname = node.get_parameter("cal_file").get_parameter_value().string_value
        if not fname:
            fname = os.environ['HOME']+'/.ros/calibration.yaml'
        with open(fname,"r") as f:
            cal_data = yaml.safe_load(f)
        cal_data["calibration"]["magnetic"]["cov"] = mag_cov.tolist()
        cal_data["calibration"]["accel"]["cov"] = accel_cov.tolist()
        cal_data["calibration"]["gyro"]["cov"] = gyro_cov.tolist()
        with open(fname,"w") as f:
            yaml.dump(cal_data, f)
        response.success = True
        response.message = "Variance calculated"
        return response

def main():
    rclpy.init()
    calc=VarianceCalc()
    rclpy.spin(calc)
