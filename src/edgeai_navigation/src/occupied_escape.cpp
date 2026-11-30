#include <chrono>
#include <cstring>
#include <mutex>
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "recovery_geometry.hpp"

namespace edgeai_navigation
{
class OccupiedEscape : public nav2_behaviors::TimedBehavior<nav2_msgs::action::DriveOnHeading>
{
  using Action = nav2_msgs::action::DriveOnHeading;
  using Result = nav2_behaviors::ResultStatus;
  using Status = nav2_behaviors::Status;
  using Steady = std::chrono::steady_clock;
public:
  nav2_core::CostmapInfoType getResourceInfo() override {return nav2_core::CostmapInfoType::LOCAL;}
  void onConfigure() override
  {
    auto node = node_.lock();
    unchecked_ = behavior_name_ == "escape_occupied_unchecked";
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
    map_sub_ = node->create_subscription<nav2_msgs::msg::Costmap>("local_costmap/costmap_raw", 1,
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr message) {std::lock_guard<std::mutex> lock(mutex_); map_ = message;});
    occupancy_service_ = node->create_service<std_srvs::srv::Trigger>(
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
  Result onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    const double distance = std::abs(command->target.x);
    if ((!unchecked_ && actual_.size() < 3) || distance <= 0.0 || distance > kMaxOccupiedEscapeDistance + 1e-6 ||
      !std::isfinite(distance) || !std::isfinite(command->speed) || command->speed == 0.0 ||
      command->target.y != 0.0 || command->target.z != 0.0 ||
      rclcpp::Duration(command->time_allowance).seconds() <= 0.0)
    {return stop(Action::Result::INVALID_INPUT);}
    speed_ = std::copysign(std::min(.03, std::abs(static_cast<double>(command->speed))), command->target.x);
    motion_ = {command->target.x < 0.0 ? "backup" : "forward", distance};
    if (unchecked_) {
      bool simulated = false;
      node_.lock()->get_parameter("use_sim_time", simulated);
      if (!simulated) {return stop(Action::Result::INVALID_INPUT);}
      if (!odomPose(initial_)) {return stop(Action::Result::TF_ERROR);}
      resetProgress(command);
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_UNCHECKED: signed distance %.3f m", command->target.x);
      return {Status::SUCCEEDED, Action::Result::NONE};
    }
    nav2_costmap_2d::Costmap2D grid;
    if (!snapshot(grid, initial_)) {return stop(Action::Result::TF_ERROR);}
    allowed_ = occupiedOverlap(grid, padded_, initial_);
    actual_allowed_ = occupiedOverlap(grid, actual_, initial_);
    if (!occupiedEscapeFree(grid, actual_, padded_, initial_, motion_, allowed_)) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_REJECTED: no swept exit meets the map bounds and endpoint criteria");
      return stop(Action::Result::UNKNOWN);
    }
    resetProgress(command);
    RCLCPP_INFO(logger_, "OCCUPIED_ESCAPE_STARTED: signed distance %.3f m, speed %.3f m/s; padded overlap %.6f m2, actual overlap %.6f m2",
      command->target.x, speed_, allowed_.area, actual_allowed_.area);
    return {Status::SUCCEEDED, Action::Result::NONE};
  }
  Result onCycleUpdate() override
  {
    if (clock_->now() > end_ || std::chrono::duration<double>(Steady::now() - start_wall_).count() > 24.) {
      return stop(Action::Result::TIMEOUT);
    }
    nav2_costmap_2d::Costmap2D grid; RecoveryPose pose;
    if (!(unchecked_ ? odomPose(pose) : snapshot(grid, pose))) {return stop(Action::Result::TF_ERROR);}
    const double distance = std::hypot(pose.x - initial_.x, pose.y - initial_.y);
    auto feedback = std::make_shared<Action::Feedback>(); feedback->distance_traveled = distance;
    action_server_->publish_feedback(feedback);
    if (unchecked_) {
      if (distance >= motion_.amount) {return stop(Action::Result::NONE, Status::SUCCEEDED);}
      return drive(distance);
    }
    const auto current = occupiedOverlap(grid, padded_, pose);
    if (!recoveryStartOccupied(grid, padded_, pose, current)) {
      stopRobot(); RCLCPP_INFO(logger_, "OCCUPIED_ESCAPE_COMPLETED: padded footprint is clear");
      return {Status::SUCCEEDED, Action::Result::NONE};
    }
    const auto physical = occupiedOverlap(grid, actual_, pose);
    if (distance >= motion_.amount) {
      if (occupiedEscapeEndpoint(physical, current, actual_allowed_, allowed_)) {
        stopRobot();
        RCLCPP_INFO(logger_, "OCCUPIED_ESCAPE_PROGRESS: traveled %.3f m; replan from measured pose", distance);
        return {Status::SUCCEEDED, Action::Result::NONE};
      }
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_LIMIT: endpoint no longer satisfies escape constraints");
      return stop(Action::Result::UNKNOWN);
    }
    RecoveryMotion remaining{motion_.kind, motion_.amount - distance};
    if (!occupiedEscapeFree(grid, actual_, padded_, pose, remaining, allowed_, &actual_allowed_)) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_INTERRUPTED: remaining motion is no longer an admissible exit");
      return stop(Action::Result::UNKNOWN);
    }
    return drive(distance);
  }
private:
  void resetProgress(const std::shared_ptr<const Action::Goal> & command)
  {
    last_distance_ = 0.;
    start_wall_ = last_motion_ = Steady::now();
    end_ = clock_->now() + rclcpp::Duration(command->time_allowance);
  }
  bool odomPose(RecoveryPose & pose)
  {
    try {
      const auto tf = tf_->lookupTransform(local_frame_, robot_base_frame_, tf2::TimePointZero);
      const double age = (clock_->now() - rclcpp::Time(tf.header.stamp)).seconds();
      if (age < 0.0 || age > .35) {return false;}
      pose = {tf.transform.translation.x, tf.transform.translation.y, tf2::getYaw(tf.transform.rotation)};
      return true;
    } catch (const tf2::TransformException &) {return false;}
  }
  Result drive(double distance)
  {
    if (distance > last_distance_ + .002) {last_distance_ = distance; last_motion_ = Steady::now();}
    if (std::chrono::duration<double>(Steady::now() - last_motion_).count() > 1.5) {
      RCLCPP_WARN(logger_, "OCCUPIED_ESCAPE_STOPPED: no measured translation; downstream safety may be stopping motion");
      return stop(Action::Result::TIMEOUT);
    }
    auto command = std::make_unique<geometry_msgs::msg::TwistStamped>();
    command->header.stamp = clock_->now(); command->header.frame_id = robot_base_frame_;
    command->twist.linear.x = speed_; vel_pub_->publish(std::move(command));
    return {Status::RUNNING, Action::Result::NONE};
  }
  Result stop(uint16_t code, Status status = Status::FAILED) {stopRobot(); return {status, code};}
  bool snapshot(nav2_costmap_2d::Costmap2D & grid, RecoveryPose & pose)
  {
    nav2_msgs::msg::Costmap::ConstSharedPtr map;
    {std::lock_guard<std::mutex> lock(mutex_); map = map_;}
    if (!map) {return false;}
    const auto & m = map->metadata;
    const double age = (clock_->now() - rclcpp::Time(map->header.stamp)).seconds();
    if (age < 0.0 || age > .35 || m.resolution <= 0.0 || m.size_x == 0 || m.size_y == 0 ||
      map->data.size() != static_cast<size_t>(m.size_x) * m.size_y) {return false;}
    try {
      const auto current = tf_->lookupTransform(map->header.frame_id, robot_base_frame_, tf2::TimePointZero);
      const double tf_age = (clock_->now() - rclcpp::Time(current.header.stamp)).seconds();
      if (tf_age < 0.0 || tf_age > .35) {return false;}
      pose = {current.transform.translation.x, current.transform.translation.y, tf2::getYaw(current.transform.rotation)};
    } catch (const tf2::TransformException &) {return false;}
    grid.resizeMap(m.size_x, m.size_y, m.resolution, m.origin.position.x, m.origin.position.y);
    std::memcpy(grid.getCharMap(), map->data.data(), map->data.size()); return true;
  }
  std::mutex mutex_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr map_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr occupancy_service_;
  nav2_msgs::msg::Costmap::ConstSharedPtr map_;
  bool unchecked_ = false;
  Polygon actual_, padded_;
  RecoveryPose initial_{};
  RecoveryMotion motion_;
  OccupancyOverlap allowed_, actual_allowed_;
  double speed_ = 0.0, last_distance_ = 0.0;
  rclcpp::Time end_{0, 0, RCL_ROS_TIME};
  Steady::time_point start_wall_, last_motion_;
};
}  // namespace edgeai_navigation
PLUGINLIB_EXPORT_CLASS(edgeai_navigation::OccupiedEscape, nav2_core::Behavior)
