#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"

class GyroOdometry : public rclcpp::Node
{
public:
  GyroOdometry()
  : Node("gyro_odometry"),
    gyro_weight_(declare_parameter("gyro_weight", 0.75)),
    max_gap_(declare_parameter("gyro_max_gap_s", 0.04)),
    zero_rate_(declare_parameter("gyro_zero_rate_rad_s", 0.007)),
    tf_(*this)
  {
    if (!(gyro_weight_ >= 0 && gyro_weight_ <= 1) ||
      !std::isfinite(max_gap_) || max_gap_ <= 0 ||
      !std::isfinite(zero_rate_) || zero_rate_ < 0)
    {
      throw std::invalid_argument("Invalid gyro odometry parameters");
    }
    odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data_raw", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu & msg) {on_imu(msg);});
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "wheel/odom", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry & msg) {on_wheel(msg);});
  }

private:
  struct GyroSample
  {
    double stamp;
    double rate;
  };

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    // The configured IMU z axis is aligned with the robot's vertical axis.
    const double rate = msg.angular_velocity.z;
    if (!std::isfinite(rate) || msg.angular_velocity_covariance[0] == -1) {
      return;
    }
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    if (!gyro_.empty() && stamp <= gyro_.back().stamp) {
      if (gyro_.back().stamp - stamp <= max_gap_) {
        return;
      }
      gyro_.clear();  // New simulation time epoch.
    }
    gyro_.push_back({stamp, rate});
    if (gyro_.size() > 128) {
      gyro_.pop_front();
    }
  }

  std::optional<double> gyro_turn(double start, double end)
  {
    while (gyro_.size() > 1 && gyro_[1].stamp <= start) {
      gyro_.pop_front();
    }
    if (gyro_.empty() || std::abs(start - gyro_.front().stamp) > max_gap_) {
      return std::nullopt;
    }
    double time = std::clamp(gyro_.front().stamp, start, end);
    double integral = gyro_.front().rate * (time - start);
    if (time == end) {
      return integral;
    }
    for (std::size_t i = 1; i < gyro_.size(); ++i) {
      const auto & left = gyro_[i - 1];
      const auto & right = gyro_[i];
      const double width = right.stamp - left.stamp;
      if (width > max_gap_) {
        return std::nullopt;
      }
      const double stop = std::min(end, right.stamp);
      const double midpoint = (time + stop) * 0.5;
      const double rate = left.rate + (right.rate - left.rate) * (midpoint - left.stamp) / width;
      integral += rate * (stop - time);
      time = stop;
      if (time == end) {
        return integral;
      }
    }
    if (end - gyro_.back().stamp <= max_gap_) {
      return integral + gyro_.back().rate * (end - time);
    }
    return std::nullopt;
  }

  void on_wheel(const nav_msgs::msg::Odometry & msg)
  {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    if (!std::isfinite(yaw) || !std::isfinite(p.x) || !std::isfinite(p.y)) {
      return;
    }
    auto fused = msg;
    if (!last_stamp_ || stamp < *last_stamp_) {
      if (last_stamp_) {
        gyro_.clear();
      }
      x_ = p.x;
      y_ = p.y;
      yaw_ = yaw;
    } else {
      const double dt = stamp - *last_stamp_;
      if (dt == 0) {
        return;
      }
      const double wheel_turn = wrap(yaw - last_wheel_yaw_);
      const double dx = p.x - last_wheel_x_;
      const double dy = p.y - last_wheel_y_;
      double turn = wheel_turn;
      if (auto measured_turn = gyro_turn(*last_stamp_, stamp)) {
        if (std::abs(wheel_turn) < 1e-6 && std::abs(*measured_turn) <= zero_rate_ * dt) {
          *measured_turn = 0;
        }
        turn += gyro_weight_ * (*measured_turn - wheel_turn);
        fused.twist.twist.angular.z = turn / dt;
      }
      // Keep the wheel displacement but rotate it to the fused midpoint heading.
      const double correction = yaw_ - last_wheel_yaw_ + 0.5 * (turn - wheel_turn);
      const double c = std::cos(correction);
      const double s = std::sin(correction);
      x_ += c * dx - s * dy;
      y_ += s * dx + c * dy;
      yaw_ = wrap(yaw_ + turn);
    }
    last_stamp_ = stamp;
    last_wheel_x_ = p.x;
    last_wheel_y_ = p.y;
    last_wheel_yaw_ = yaw;

    auto & pose = fused.pose.pose;
    pose.position.x = x_;
    pose.position.y = y_;
    pose.orientation.x = 0;
    pose.orientation.y = 0;
    pose.orientation.z = std::sin(0.5 * yaw_);
    pose.orientation.w = std::cos(0.5 * yaw_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = fused.header;
    tf.child_frame_id = fused.child_frame_id;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.translation.z = pose.position.z;
    tf.transform.rotation = pose.orientation;
    tf_.sendTransform(tf);
    odom_->publish(fused);
  }

  static double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

  const double gyro_weight_, max_gap_, zero_rate_;
  std::deque<GyroSample> gyro_;
  std::optional<double> last_stamp_;
  double last_wheel_x_ = 0, last_wheel_y_ = 0, last_wheel_yaw_ = 0;
  double x_ = 0, y_ = 0, yaw_ = 0;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GyroOdometry>());
  rclcpp::shutdown();
  return 0;
}
