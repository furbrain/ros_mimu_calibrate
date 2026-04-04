#include <array>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "yaml-cpp/yaml.h"
#include <Eigen/Dense>

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Load a 3-vector from a YAML sequence node.
static Eigen::Vector3d load_vec3(const YAML::Node &node)
{
    return Eigen::Vector3d{
        node[0].as<double>(),
        node[1].as<double>(),
        node[2].as<double>()
    };
}

/// Load a 3×3 matrix from a YAML sequence-of-sequences node (row-major).
static Eigen::Matrix3d load_mat3(const YAML::Node &node)
{
    Eigen::Matrix3d m;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            m(r, c) = node[r][c].as<double>();
    return m;
}

/// Apply sensor calibration matching Python's mag_cal Sensor.apply():
///   data -= centre
///   data = np.dot(data.reshape((1,3)), transform)[0]
///
/// This is row-vector * matrix:  out^T = transform^T * (data - centre)
/// Written in Eigen column-vector convention: out = transform^T * (data - centre)
/// NOTE: for a symmetric transform these are identical, but this matches the
/// Python convention explicitly.
static Eigen::Vector3d sensor_apply(const Eigen::Vector3d &data,
                                    const Eigen::Vector3d &centre,
                                    const Eigen::Matrix3d &transform)
{
    // Row-vector left-multiply: (data - centre)^T  *  transform
    // = (transform^T * (data - centre))  when written as column vectors.
    Eigen::RowVector3d row = (data - centre).transpose();
    return (row * transform).transpose();
}

/// Pack an Eigen vector into a geometry_msgs Vector3.
static geometry_msgs::msg::Vector3 to_vector3(const Eigen::Vector3d &v)
{
    geometry_msgs::msg::Vector3 msg;
    msg.x = v.x();
    msg.y = v.y();
    msg.z = v.z();
    return msg;
}

/// Unpack a geometry_msgs Vector3 into an Eigen vector.
static Eigen::Vector3d from_vector3(const geometry_msgs::msg::Vector3 &v)
{
    return Eigen::Vector3d{v.x, v.y, v.z};
}

/// Check whether a nested YAML key path exists.
static bool check_has_keys(const YAML::Node &root,
                            std::initializer_list<const char *> keys)
{
   YAML::Node cur = Clone(root);  // Clone to avoid mutating the original
    for (const char *k : keys) {
        if (!cur.IsMap() || !cur[k]) return false;
        cur = cur[k];
    }
    return true;
}

// ---------------------------------------------------------------------------
// RectifyMagNode
// ---------------------------------------------------------------------------

class RectifyMagNode
{
public:
    RectifyMagNode(rclcpp::Node *node, const YAML::Node &cal_data)
        : node_(node)
    {
        pub_ = node->create_publisher<sensor_msgs::msg::MagneticField>("magnetic_rect", 5);
        sub_ = node->create_subscription<sensor_msgs::msg::MagneticField>(
            "magnetic_raw", 5,
            [this](sensor_msgs::msg::MagneticField::SharedPtr msg) { callback(msg); });
        update_sensor(cal_data);
    }

    void update_sensor(const YAML::Node &cal_data)
    {
        if (check_has_keys(cal_data, {"calibration", "magnetic", "sensor"})) {
            const auto &s = cal_data["calibration"]["magnetic"]["sensor"];
            centre_    = load_vec3(s["centre"]);
            transform_ = load_mat3(s["transform"]);
            valid_     = true;

            // Optional covariance (9 elements); default zeros.
            cov_.fill(0.0);
            if (cal_data["calibration"]["magnetic"]["cov"]) {
                auto c = cal_data["calibration"]["magnetic"]["cov"];
                for (std::size_t i = 0; i < 9; ++i)
                    cov_[i] = c[i].as<double>();
            }

            // Optional time offset (seconds).
            time_offset_ns_ = 0;
            if (cal_data["calibration"]["time_offset"]) {
                double secs = cal_data["calibration"]["time_offset"].as<double>();
                time_offset_ns_ = static_cast<int64_t>(secs * 1e9);
            }
        } else {
            RCLCPP_WARN(node_->get_logger(),
                        "No Magnetometer data found in calibration file");
            valid_ = false;
            cov_.fill(0.0);
            time_offset_ns_ = 0;
        }
    }

private:
    void callback(sensor_msgs::msg::MagneticField::SharedPtr point)
    {
        if (!valid_) return;

        sensor_msgs::msg::MagneticField out;
        out.header = point->header;

        // Apply time offset.
        int64_t stamp_ns =
            static_cast<int64_t>(point->header.stamp.sec) * 1'000'000'000LL +
            point->header.stamp.nanosec + time_offset_ns_;
        out.header.stamp.sec     = static_cast<int32_t>(stamp_ns / 1'000'000'000LL);
        out.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1'000'000'000LL);

        Eigen::Vector3d raw = from_vector3(point->magnetic_field);
        out.magnetic_field  = to_vector3(sensor_apply(raw, centre_, transform_));
        out.magnetic_field_covariance = cov_;

        pub_->publish(out);
    }

    rclcpp::Node *node_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr sub_;

    Eigen::Vector3d centre_    = Eigen::Vector3d::Zero();
    Eigen::Matrix3d transform_ = Eigen::Matrix3d::Identity();
    std::array<double, 9> cov_{};
    int64_t time_offset_ns_ = 0;
    bool valid_              = false;
};

// ---------------------------------------------------------------------------
// RectifyImuNode
// ---------------------------------------------------------------------------

class RectifyImuNode
{
public:
    RectifyImuNode(rclcpp::Node *node, const YAML::Node &cal_data)
        : node_(node)
    {
        pub_ = node->create_publisher<sensor_msgs::msg::Imu>("imu_rect", 5);
        sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
            "imu_raw", 5,
            [this](sensor_msgs::msg::Imu::SharedPtr msg) { callback(msg); });
        update_sensor(cal_data);
    }

    void update_sensor(const YAML::Node &cal_data)
    {
        // --- Accelerometer ---
        if (check_has_keys(cal_data, {"calibration", "accel", "sensor"})) {
            const auto &s = cal_data["calibration"]["accel"]["sensor"];
            accel_centre_    = load_vec3(s["centre"]);
            accel_transform_ = load_mat3(s["transform"]);
            accel_valid_     = true;

            RCLCPP_INFO(node_->get_logger(), "Accel centre:    [%f, %f, %f]",
                        accel_centre_.x(), accel_centre_.y(), accel_centre_.z());

            accel_cov_.fill(0.0);
            if (cal_data["calibration"]["accel"]["cov"]) {
                auto c = cal_data["calibration"]["accel"]["cov"];
                for (std::size_t i = 0; i < 9; ++i)
                    accel_cov_[i] = c[i].as<double>();
            }

            time_offset_ns_ = 0;
            if (cal_data["calibration"]["time_offset"]) {
                double secs = cal_data["calibration"]["time_offset"].as<double>();
                time_offset_ns_ = static_cast<int64_t>(secs * 1e9);
            }
        } else {
            RCLCPP_WARN(node_->get_logger(),
                        "No Accelerometer data found in calibration file");
            accel_valid_ = false;
            accel_cov_.fill(0.0);
            time_offset_ns_ = 0;
        }

        // --- Gyroscope ---
        if (check_has_keys(cal_data, {"calibration", "gyro"})) {
            const auto &g = cal_data["calibration"]["gyro"];

            gyro_cov_.fill(0.0);
            if (g["cov"]) {
                auto c = g["cov"];
                for (std::size_t i = 0; i < 9; ++i)
                    gyro_cov_[i] = c[i].as<double>();
            }

            gyro_bias_ = Eigen::Vector3d::Zero();
            if (g["bias"]) {
                gyro_bias_ = load_vec3(g["bias"]);
            }
        } else {
            RCLCPP_WARN(node_->get_logger(),
                        "No Gyro data found in calibration file");
            gyro_cov_.fill(0.0);
            gyro_bias_ = Eigen::Vector3d::Zero();
        }
    }

private:
    void callback(sensor_msgs::msg::Imu::SharedPtr point)
    {
        if (!accel_valid_) return;

        sensor_msgs::msg::Imu out;
        out.header = point->header;

        // Apply time offset.
        int64_t stamp_ns =
            static_cast<int64_t>(point->header.stamp.sec) * 1'000'000'000LL +
            point->header.stamp.nanosec + time_offset_ns_;
        out.header.stamp.sec     = static_cast<int32_t>(stamp_ns / 1'000'000'000LL);
        out.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1'000'000'000LL);

        // Accelerometer.
        Eigen::Vector3d raw_accel = from_vector3(point->linear_acceleration);
        out.linear_acceleration   = to_vector3(
            sensor_apply(raw_accel, accel_centre_, accel_transform_));
        out.linear_acceleration_covariance = accel_cov_;

        // Gyroscope (bias subtraction only; axis remapping omitted).
        Eigen::Vector3d raw_gyro = from_vector3(point->angular_velocity) - gyro_bias_;
        out.angular_velocity     = to_vector3(raw_gyro);
        out.angular_velocity_covariance = gyro_cov_;

        pub_->publish(out);
    }

    rclcpp::Node *node_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;

    Eigen::Vector3d accel_centre_    = Eigen::Vector3d::Zero();
    Eigen::Matrix3d accel_transform_ = Eigen::Matrix3d::Identity();
    std::array<double, 9> accel_cov_{};
    int64_t time_offset_ns_ = 0;
    bool accel_valid_        = false;

    Eigen::Vector3d gyro_bias_      = Eigen::Vector3d::Zero();
    std::array<double, 9> gyro_cov_{};
};

// ---------------------------------------------------------------------------
// RectifyNode  (the actual rclcpp::Node)
// ---------------------------------------------------------------------------

class RectifyNode : public rclcpp::Node
{
public:
    RectifyNode()
        : rclcpp::Node("rectify")
    {
        declare_parameter<std::string>("cal_file", "");

        auto cal_data = get_sensor_data();
        mag_node_ = std::make_unique<RectifyMagNode>(this, cal_data);
        imu_node_ = std::make_unique<RectifyImuNode>(this, cal_data);

        reload_service_ = create_service<std_srvs::srv::Trigger>(
            "~/reload",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr  /*req*/,
                         std_srvs::srv::Trigger::Response::SharedPtr  rsp)
            {
                auto cal_data = get_sensor_data();
                mag_node_->update_sensor(cal_data);
                imu_node_->update_sensor(cal_data);
                rsp->success = true;
                rsp->message = "IMU calibration reloaded";
            });
    }

private:
    YAML::Node get_sensor_data()
    {
        std::string fname = get_parameter("cal_file").as_string();
        if (fname.empty()) {
            const char *home = std::getenv("HOME");
            fname = std::string(home ? home : "") + "/.ros/imu_calibration.yaml";
        }
        RCLCPP_INFO(get_logger(), "Loading calibration from: %s", fname.c_str());
        auto node = YAML::LoadFile(fname);
        RCLCPP_INFO(get_logger(), "Root node type: %d (Map=4)", node.Type());  // 4 = Map
        return node;
    }

    std::unique_ptr<RectifyMagNode> mag_node_;
    std::unique_ptr<RectifyImuNode> imu_node_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_service_;
};

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RectifyNode>());
    rclcpp::shutdown();
    return 0;
}
