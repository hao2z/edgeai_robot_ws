#include <chrono>
#include <cstring>
#include <mutex>
#include "nav2_msgs/action/spin.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "recovery_geometry.hpp"
#include "recovery_tf_timing.hpp"

namespace edgeai_navigation
{
template<class Action, bool Rotation>
class EscapeMotion : public nav2_behaviors::TimedBehavior<Action>
{
  using Base = nav2_behaviors::TimedBehavior<Action>;
  using Base::node_; using Base::behavior_name_; using Base::logger_;
  using Base::clock_; using Base::tf_; using Base::local_frame_;
  using Base::robot_base_frame_; using Base::vel_pub_; using Base::action_server_;
  using Base::stopRobot;
  using Result = nav2_behaviors::ResultStatus;
  using Status = nav2_behaviors::Status;
  using Steady = std::chrono::steady_clock;
public:
  nav2_core::CostmapInfoType getResourceInfo() override {return nav2_core::CostmapInfoType::LOCAL;}
  void onConfigure() override
  {
    auto node = node_.lock();
    auto timing = [&](const std::string & name, double & value) {
        nav2_util::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(value));
        node->get_parameter(name, value);
        if (!std::isfinite(value) || value < 0.0) {throw std::runtime_error(name + " must be finite and nonnegative");}
      };
    timing("recovery_no_progress_timeout_s", no_progress_timeout_);
    timing("recovery_progress_distance_m", progress_distance_);
    timing("recovery_tf_max_age_s", tf_timing_.max_age);
    timing("recovery_tf_future_tolerance_s", tf_timing_.future_tolerance);
    timing("recovery_tf_wait_timeout_s", tf_timing_.wait_timeout);
    unchecked_ = behavior_name_.size() >= 10 && behavior_name_.compare(behavior_name_.size() - 10, 10, "_unchecked") == 0;
    timing("recovery_map_max_age_s", map_max_age_);
    timing("recovery_max_translation_m", max_translation_);
    timing("recovery_max_rotation_rad", max_rotation_);
    timing("recovery_linear_speed_mps", linear_speed_);
    timing("recovery_angular_speed_radps", angular_speed_);
    timing("recovery_progress_angle_rad", progress_angle_);
    if (unchecked_) {
      timing("recovery_unchecked_tf_max_age_s", tf_timing_.max_age);
      timing("recovery_unchecked_tf_future_tolerance_s", tf_timing_.future_tolerance);
      timing("recovery_unchecked_tf_wait_timeout_s", tf_timing_.wait_timeout);
    }
    if (unchecked_) {return;}
    std::string text;
    nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + ".actual_footprint", rclcpp::ParameterValue("[]"));
    nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + ".footprint_padding", rclcpp::ParameterValue(.01));
    node->get_parameter(behavior_name_ + ".actual_footprint", text);
    double padding; node->get_parameter(behavior_name_ + ".footprint_padding", padding);
    if (text != "[]") {nav2_costmap_2d::makeFootprintFromString(text, actual_);}
    padded_ = actual_;
    if (padding >= 0.0 && std::isfinite(padding)) {nav2_costmap_2d::padFootprint(padded_, padding);}
    else {actual_.clear(); padded_.clear();}
    std::string costmap_topic;
    node->get_parameter("local_costmap_topic", costmap_topic);
    map_sub_ = node->template create_subscription<nav2_msgs::msg::Costmap>(costmap_topic, 1,
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr message) {std::lock_guard<std::mutex> lock(mutex_); map_ = message;});
    occupancy_service_ = node->template create_service<std_srvs::srv::Trigger>(
      behavior_name_ + "/start_occupancy",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response)
      {
        nav2_costmap_2d::Costmap2D grid;
        RecoveryPose pose;
        if (padded_.size() < 3 || !snapshot(grid, pose)) {
          response->message = "Fresh local costmap, footprint or TF unavailable";
          return;
        }
        const auto overlap = occupiedOverlap(grid, padded_, pose);
        if (!overlap.valid) {
          response->message = "Footprint intersects unknown cells or map boundary";
          return;
        }
        response->success = true;
        response->message = recoveryStartOccupied(grid, padded_, pose, overlap) ? "occupied" : "clear";
      });
  }
  Result onRun(const std::shared_ptr<const typename Action::Goal> command) override
  {
    double requested;
    if constexpr (Rotation) {
      requested = command->target_yaw;
      speed_ = std::copysign(angular_speed_, requested);
      motion_ = {"spin", requested};
    } else {
      requested = command->target.x;
      if (!std::isfinite(command->speed) || command->speed == 0.0 ||
        command->target.y != 0.0 || command->target.z != 0.0)
      {
        tf_detail_ = "invalid command: x=" + std::to_string(command->target.x) +
          " y=" + std::to_string(command->target.y) + " z=" + std::to_string(command->target.z) +
          " speed=" + std::to_string(command->speed);
        return stop(Action::Result::INVALID_INPUT);
      }
      speed_ = std::copysign(std::min(linear_speed_, std::abs(static_cast<double>(command->speed))), requested);
      motion_ = {requested < 0.0 ? "backup" : "forward", std::abs(requested)};
    }
    if ((!unchecked_ && actual_.size() < 3) || !std::isfinite(requested) || requested == 0.0 ||
      std::abs(requested) > (Rotation ? max_rotation_ : max_translation_) + 1e-6 ||
      !std::isfinite(speed_) || speed_ == 0.0 || rclcpp::Duration(command->time_allowance).seconds() <= 0.0)
    {
      // Field runs (2026-12-15) rejected most translations here; log the inputs.
      tf_detail_ = "invalid input: requested=" + std::to_string(requested) +
        " limit=" + std::to_string(Rotation ? max_rotation_ : max_translation_) +
        " speed=" + std::to_string(speed_) +
        " time_allowance=" + std::to_string(rclcpp::Duration(command->time_allowance).seconds()) +
        " footprint_points=" + std::to_string(actual_.size());
      return stop(invalidInputCode());
    }
    initialized_ = false;
    tf_detail_.clear();
    tf_timing_.reset();
    resetProgress(command);
    if (unchecked_) {
      bool simulated = false;
      node_.lock()->get_parameter("use_sim_time", simulated);
      if (!simulated) {return stop(invalidInputCode());}
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_UNCHECKED: %s %.3f", motion_.kind.c_str(), requested);
    }
    // Accept the action even if TF is temporarily absent. The update loop waits
    // while stopped, then establishes the starting pose from a fresh transform.
    return {Status::SUCCEEDED, Action::Result::NONE};
  }
  Result initializeMotion(nav2_costmap_2d::Costmap2D & grid, const RecoveryPose & pose)
  {
    initial_ = pose; last_yaw_ = pose.yaw; turned_ = 0.0;
    initialized_ = true;
    if (unchecked_) {return {Status::RUNNING, Action::Result::NONE};}
    allowed_ = occupiedOverlap(grid, padded_, initial_);
    actual_allowed_ = occupiedOverlap(grid, actual_, initial_);
    occupied_start_ = recoveryStartOccupied(grid, padded_, initial_, allowed_);
    if (!motionAllowed(grid, initial_, motion_)) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_REJECTED: no swept exit meets the map bounds and endpoint criteria");
      return stop(Action::Result::UNKNOWN);
    }
    RCLCPP_INFO(logger_, "OCCUPIED_ESCAPE_STARTED: motion %.3f, speed %.3f; padded overlap %.6f m2, actual overlap %.6f m2",
      std::copysign(motion_.amount, speed_), speed_, allowed_.area, actual_allowed_.area);
    return {Status::RUNNING, Action::Result::NONE};
  }
  Result onCycleUpdate() override
  {
    if (clock_->now() > end_) {
      return stop(Action::Result::TIMEOUT);
    }
    nav2_costmap_2d::Costmap2D grid; RecoveryPose pose;
    tf_problem_ = false;
    tf_detail_.clear();
    if (!(unchecked_ ? odomPose(pose) : snapshot(grid, pose))) {
      if (!tf_problem_) {return stop(Action::Result::TF_ERROR);}
      stopRobot();
      const bool first = !tf_timing_.missing_since;
      const double now = std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
      if (first) {RCLCPP_WARN(logger_, "RECOVERY_TF_WAIT: %s; waiting stopped for up to %.2f s", tf_detail_.c_str(), tf_timing_.wait_timeout);}
      if (tf_timing_.expired(now)) {
        RCLCPP_WARN(logger_, "RECOVERY_TF_TIMEOUT: %s", tf_detail_.c_str());
        return stop(Action::Result::TF_ERROR);
      }
      last_motion_ = clock_->now();
      return {Status::RUNNING, Action::Result::NONE};
    }
    if (tf_timing_.missing_since) {RCLCPP_INFO(logger_, "RECOVERY_TF_RESUMED: continuing escape");}
    tf_timing_.reset();
    if (!initialized_) {
      const auto result = initializeMotion(grid, pose);
      if (result.status != Status::RUNNING) {return result;}
      last_motion_ = clock_->now();
    }
    const double yaw_step = std::atan2(std::sin(pose.yaw - last_yaw_), std::cos(pose.yaw - last_yaw_));
    if constexpr (Rotation) {turned_ += yaw_step; last_yaw_ = pose.yaw;}
    const double distance = Rotation ? std::copysign(1.0, motion_.amount) * turned_ :
      std::hypot(pose.x - initial_.x, pose.y - initial_.y);
    auto feedback = std::make_shared<typename Action::Feedback>();
    if constexpr (Rotation) {feedback->angular_distance_traveled = turned_;}
    else {feedback->distance_traveled = distance;}
    action_server_->publish_feedback(feedback);
    if (unchecked_) {
      if (distance >= std::abs(motion_.amount)) {return stop(Action::Result::NONE, Status::SUCCEEDED);}
      return drive(distance);
    }
    const auto current = occupiedOverlap(grid, padded_, pose);
    // Local clearance is not proof that the global start is usable. Finish
    // this bounded motion; the BT tests the actual start with the planner.
    const auto physical = occupiedOverlap(grid, actual_, pose);
    if (distance >= std::abs(motion_.amount)) {
      if (occupiedEscapeEndpoint(physical, current, actual_allowed_, allowed_)) {
        stopRobot();
        RCLCPP_INFO(logger_, "OCCUPIED_ESCAPE_PROGRESS: traveled %.3f %s; replan from measured pose", distance, Rotation ? "rad" : "m");
        return {Status::SUCCEEDED, Action::Result::NONE};
      }
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_LIMIT: endpoint no longer satisfies escape constraints");
      return stop(Action::Result::UNKNOWN);
    }
    RecoveryMotion remaining{motion_.kind, Rotation ? std::copysign(std::abs(motion_.amount) - distance, motion_.amount) : motion_.amount - distance};
    if (!motionAllowed(grid, pose, remaining)) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_INTERRUPTED: remaining motion is no longer an admissible exit");
      return stop(Action::Result::UNKNOWN);
    }
    return drive(distance);
  }
private:
  bool motionAllowed(nav2_costmap_2d::Costmap2D & grid, const RecoveryPose & pose,
    const RecoveryMotion & motion)
  {
    if (!occupied_start_) {return motionFree(grid, padded_, pose, motion);}
    return occupiedEscapeFree(grid, actual_, padded_, pose, motion, allowed_, &actual_allowed_);
  }
  static constexpr uint16_t invalidInputCode()
  {
    if constexpr (Rotation) {return Action::Result::UNKNOWN;}
    else {return Action::Result::INVALID_INPUT;}
  }
  void resetProgress(const std::shared_ptr<const typename Action::Goal> & command)
  {
    last_distance_ = 0.;
    last_motion_ = clock_->now();
    end_ = clock_->now() + rclcpp::Duration(command->time_allowance);
  }
  bool odomPose(RecoveryPose & pose)
  {
    try {
      const auto tf = tf_->lookupTransform(local_frame_, robot_base_frame_, tf2::TimePointZero);
      const double age = (clock_->now() - rclcpp::Time(tf.header.stamp)).seconds();
      if (!checkTfAge(age)) {return false;}
      pose = {tf.transform.translation.x, tf.transform.translation.y, tf2::getYaw(tf.transform.rotation)};
      return true;
    } catch (const tf2::TransformException & error) {tf_problem_ = true; tf_detail_ = error.what(); return false;}
  }
  Result drive(double distance)
  {
    if (distance > last_distance_ + (Rotation ? progress_angle_ : progress_distance_)) {last_distance_ = distance; last_motion_ = clock_->now();}
    if ((clock_->now() - last_motion_).seconds() > no_progress_timeout_) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_STOPPED: no measured motion; downstream safety may be stopping motion");
      return stop(Action::Result::TIMEOUT);
    }
    auto command = std::make_unique<geometry_msgs::msg::TwistStamped>();
    command->header.stamp = clock_->now(); command->header.frame_id = robot_base_frame_;
    if constexpr (Rotation) {command->twist.angular.z = speed_;}
    else {command->twist.linear.x = speed_;}
    vel_pub_->publish(std::move(command));
    return {Status::RUNNING, Action::Result::NONE};
  }
  Result stop(uint16_t code, Status status = Status::FAILED)
  {
    stopRobot();
    if (status == Status::FAILED) {RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_FAILED: code=%u, %s", static_cast<unsigned>(code), tf_detail_.c_str());}
    return {status, code};
  }
  bool checkTfAge(double age)
  {
    if (tf_timing_.fresh(age)) {return true;}
    tf_problem_ = true;
    tf_detail_ = "TF age=" + std::to_string(age) + " s, allowed=[-" +
      std::to_string(tf_timing_.future_tolerance) + ", " + std::to_string(tf_timing_.max_age) + "]";
    return false;
  }
  bool snapshot(nav2_costmap_2d::Costmap2D & grid, RecoveryPose & pose)
  {
    nav2_msgs::msg::Costmap::ConstSharedPtr map;
    {std::lock_guard<std::mutex> lock(mutex_); map = map_;}
    if (!map) {return false;}
    const auto & m = map->metadata;
    const double age = (clock_->now() - rclcpp::Time(map->header.stamp)).seconds();
    if (age < 0.0 || age > map_max_age_ || m.resolution <= 0.0 || m.size_x == 0 || m.size_y == 0 ||
      map->data.size() != static_cast<size_t>(m.size_x) * m.size_y) {return false;}
    try {
      const auto current = tf_->lookupTransform(map->header.frame_id, robot_base_frame_, tf2::TimePointZero);
      const double tf_age = (clock_->now() - rclcpp::Time(current.header.stamp)).seconds();
      if (!checkTfAge(tf_age)) {return false;}
      pose = {current.transform.translation.x, current.transform.translation.y, tf2::getYaw(current.transform.rotation)};
    } catch (const tf2::TransformException & error) {tf_problem_ = true; tf_detail_ = error.what(); return false;}
    grid.resizeMap(m.size_x, m.size_y, m.resolution, m.origin.position.x, m.origin.position.y);
    std::memcpy(grid.getCharMap(), map->data.data(), map->data.size()); return true;
  }
  std::mutex mutex_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr map_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr occupancy_service_;
  nav2_msgs::msg::Costmap::ConstSharedPtr map_;
  bool unchecked_ = false;
  bool occupied_start_ = false;
  bool initialized_ = false, tf_problem_ = false;
  RecoveryTfTiming tf_timing_;
  std::string tf_detail_;
  Polygon actual_, padded_;
  RecoveryPose initial_{};
  RecoveryMotion motion_;
  OccupancyOverlap allowed_, actual_allowed_;
  double speed_ = 0.0, last_distance_ = 0.0;
  rclcpp::Time end_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_motion_{0, 0, RCL_ROS_TIME};
  double no_progress_timeout_ = 1.5, progress_distance_ = .002, progress_angle_ = .01;
  double max_translation_ = .20, max_rotation_ = .60, linear_speed_ = .03, angular_speed_ = .20;
  double map_max_age_ = .35, last_yaw_ = 0.0, turned_ = 0.0;
};
class OccupiedEscape : public EscapeMotion<nav2_msgs::action::DriveOnHeading, false> {};
class OccupiedSpin : public EscapeMotion<nav2_msgs::action::Spin, true> {};
}  // namespace edgeai_navigation
PLUGINLIB_EXPORT_CLASS(edgeai_navigation::OccupiedEscape, nav2_core::Behavior)

PLUGINLIB_EXPORT_CLASS(edgeai_navigation::OccupiedSpin, nav2_core::Behavior)
