#include <array>
#include <cmath>
#include <memory>
#include <numeric>
#include <vector>

#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_srvs/srv/trigger.hpp"

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

using Point3 = std::array<double, 3>;

static Point3 vector_as_array(const geometry_msgs::msg::Vector3 & v)
{
  return {v.x, v.y, v.z};
}

/// Builds a sensor_msgs/PointCloud2 (XYZ float32) from a vector of points.
static sensor_msgs::msg::PointCloud2 create_cloud_xyz32(
  const std::vector<Point3> & points,
  const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  cloud.height = 1;
  cloud.width  = static_cast<uint32_t>(points.size());
  cloud.is_dense = false;
  cloud.is_bigendian = false;

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                            "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  for (const auto & p : points) {
    *iter_x = static_cast<float>(p[0]);
    *iter_y = static_cast<float>(p[1]);
    *iter_z = static_cast<float>(p[2]);
    ++iter_x; ++iter_y; ++iter_z;
  }
  return cloud;
}

// ---------------------------------------------------------------------------
// MovementDetector
// ---------------------------------------------------------------------------

class MovementDetector
{
public:
  static constexpr int    NUM_READINGS  = 50;
  static constexpr int    NUM_CHANNELS  = 9;   // mag(3) + accel(3) + gyro(3)

  // Thresholds: 3× mag (6e-6 T), 3× accel (1.0 m/s²), 3× gyro (0.1 rad/s)
  const std::array<double, NUM_CHANNELS> MAX_READINGS = {
    6e-6, 6e-6, 6e-6,
    1.0,  1.0,  1.0,
    0.1,  0.1,  0.1
  };

  MovementDetector()
  : index_(0), full_(false)
  {
    matrix_.assign(NUM_READINGS, std::array<double, NUM_CHANNELS>{});
  }

  /// Returns true if movement is detected (any channel std-dev exceeds threshold).
  bool add(const std::array<double, NUM_CHANNELS> & values)
  {
    matrix_[index_] = values;
    ++index_;

    const int n = full_ ? NUM_READINGS : index_;
    const auto std = column_stddev(n);

    if (index_ >= NUM_READINGS) {
      full_  = true;
      index_ = 0;
    }

    for (int c = 0; c < NUM_CHANNELS; ++c) {
      if (std[c] > MAX_READINGS[c]) return true;
    }
    return false;
  }

private:
  std::vector<std::array<double, NUM_CHANNELS>> matrix_;
  int  index_;
  bool full_;

  std::array<double, NUM_CHANNELS> column_stddev(int n) const
  {
    std::array<double, NUM_CHANNELS> mean{}, var{};
    for (int r = 0; r < n; ++r)
      for (int c = 0; c < NUM_CHANNELS; ++c)
        mean[c] += matrix_[r][c];
    for (auto & m : mean) m /= n;

    for (int r = 0; r < n; ++r)
      for (int c = 0; c < NUM_CHANNELS; ++c) {
        double d = matrix_[r][c] - mean[c];
        var[c] += d * d;
      }

    std::array<double, NUM_CHANNELS> stddev{};
    for (int c = 0; c < NUM_CHANNELS; ++c)
      stddev[c] = std::sqrt(var[c] / n);
    return stddev;
  }
};

// ---------------------------------------------------------------------------
// UniqueCloud  (brute-force nearest-neighbour – avoids a KDTree dependency)
// For large point sets consider replacing the novel() search with nanoflann.
// ---------------------------------------------------------------------------

class UniqueCloud
{
public:
  UniqueCloud(
    double proximity,
    const std::string & pub_name,
    rclcpp::Node * node)
  : proximity_(proximity)
  {
    pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(pub_name, 5);
  }

  void add_point(const Point3 & p) { points_.push_back(p); }

  bool novel(const Point3 & p) const
  {
    if (proximity_ == 0.0 || points_.empty()) return true;
    for (const auto & q : points_) {
      double dist2 = 0.0;
      for (int i = 0; i < 3; ++i) dist2 += (p[i] - q[i]) * (p[i] - q[i]);
      if (std::sqrt(dist2) <= proximity_) return false;
    }
    return true;
  }

  void publish(const std_msgs::msg::Header & header)
  {
    pub_->publish(create_cloud_xyz32(points_, header));
  }

  void reset() { points_.clear(); }

private:
  double proximity_;
  std::vector<Point3> points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

// ---------------------------------------------------------------------------
// CollateNode
// ---------------------------------------------------------------------------

class CollateNode : public rclcpp::Node
{
public:
  CollateNode()
  : Node("collate"),
    last_ts_(this->get_clock()->now())
  {
    declare_parameter("proximity", 5e-6);
    proximity_ = get_parameter("proximity").as_double();

    // --- publishers / clouds ---
    all_mag_cloud_    = std::make_unique<UniqueCloud>(proximity_, "~/all_magnetic_points",    this);
    paired_mag_cloud_ = std::make_unique<UniqueCloud>(proximity_, "~/paired_magnetic_points", this);
    paired_accel_cloud_ = std::make_unique<UniqueCloud>(1.0,      "~/paired_accel_points",    this);

    // --- subscriptions ---
    mag_sub_ = create_subscription<sensor_msgs::msg::MagneticField>(
      "magnetic_raw", 5,
      [this](sensor_msgs::msg::MagneticField::ConstSharedPtr msg) { mag_callback(msg); });

    imu_sub_.subscribe(this, "imu_raw");
    mag_sync_sub_.subscribe(this, "magnetic_raw");

    sync_ = std::make_shared<
      message_filters::Synchronizer<
        message_filters::sync_policies::ApproximateTime<
          sensor_msgs::msg::Imu,
          sensor_msgs::msg::MagneticField>>>(
            message_filters::sync_policies::ApproximateTime<
              sensor_msgs::msg::Imu,
              sensor_msgs::msg::MagneticField>(10),
            imu_sub_, mag_sync_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.1));
    sync_->registerCallback(&CollateNode::paired_callback, this);

    // --- service ---
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "reset",
      [this](
        std_srvs::srv::Trigger::Request::SharedPtr  req,
        std_srvs::srv::Trigger::Response::SharedPtr res)
      { reset(req, res); });
  }

private:
  static constexpr int64_t SAMPLE_INTERVAL_NS  = 100'000'000LL;  // 0.1 s
  static constexpr int64_t SAMPLE_INTERVALx2_NS = 200'000'000LL; // 0.2 s

  // --- callbacks ---

  void mag_callback(sensor_msgs::msg::MagneticField::ConstSharedPtr msg)
  {
    auto point = vector_as_array(msg->magnetic_field);
    if (all_mag_cloud_->novel(point))
      all_mag_cloud_->add_point(point);
    all_mag_cloud_->publish(msg->header);
  }

  void paired_callback(
    sensor_msgs::msg::Imu::ConstSharedPtr          imu_data,
    sensor_msgs::msg::MagneticField::ConstSharedPtr magnetic_data)
  {
    rclcpp::Time stamp(imu_data->header.stamp);
    const int64_t elapsed = (stamp - last_ts_).nanoseconds();

    if (elapsed <= SAMPLE_INTERVAL_NS) return;

    if (elapsed > SAMPLE_INTERVALx2_NS)
      last_ts_ = stamp;
    else
      last_ts_ = last_ts_ + rclcpp::Duration::from_nanoseconds(SAMPLE_INTERVAL_NS);

    auto mag   = vector_as_array(magnetic_data->magnetic_field);
    auto accel = vector_as_array(imu_data->linear_acceleration);
    auto gyro  = vector_as_array(imu_data->angular_velocity);

    std::array<double, MovementDetector::NUM_CHANNELS> combined;
    std::copy(mag.begin(),   mag.end(),   combined.begin());
    std::copy(accel.begin(), accel.end(), combined.begin() + 3);
    std::copy(gyro.begin(),  gyro.end(),  combined.begin() + 6);

    bool movement = movement_detector_.add(combined);
    if (!movement) {
      if (paired_mag_cloud_->novel(mag) && paired_accel_cloud_->novel(accel)) {
        paired_mag_cloud_->add_point(mag);
        paired_accel_cloud_->add_point(accel);
        paired_mag_cloud_->publish(imu_data->header);
        paired_accel_cloud_->publish(imu_data->header);
      }
    }
  }

  void reset(
    std_srvs::srv::Trigger::Request::SharedPtr  /*req*/,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    all_mag_cloud_->reset();
    paired_mag_cloud_->reset();
    paired_accel_cloud_->reset();
    res->success = true;
    res->message = "Calibration sample reset";
  }

  // --- members ---
  double proximity_;
  rclcpp::Time last_ts_;
  MovementDetector movement_detector_;

  std::unique_ptr<UniqueCloud> all_mag_cloud_;
  std::unique_ptr<UniqueCloud> paired_mag_cloud_;
  std::unique_ptr<UniqueCloud> paired_accel_cloud_;

  rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Imu>           imu_sub_;
  message_filters::Subscriber<sensor_msgs::msg::MagneticField> mag_sync_sub_;

  std::shared_ptr<
    message_filters::Synchronizer<
      message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Imu,
        sensor_msgs::msg::MagneticField>>> sync_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
};

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CollateNode>());
  rclcpp::shutdown();
  return 0;
}
