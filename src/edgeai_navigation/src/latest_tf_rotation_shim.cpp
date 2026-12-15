// Copyright (c) 2021 Samsung Research America
// Modifications copyright (c) 2026 KTH EdgeAI team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Fork of nav2_rotation_shim_controller 1.3.13 (robots run 1.3.10, which
// differs only by the max_cost_threshold parameter whose default equals the
// old hard-coded LETHAL_OBSTACLE check).
//
// The only behavioural change: the goal and sampled path point are transformed
// with the LATEST available TF instead of TF at clock now(). Upstream asks for
// "now" through nav2_util::transformPoseInTargetFrame with its fixed 0.1 s
// wait. On the physical robots a TF link regularly goes >100 ms without a new
// stamp, so the lookup blocked the control loop for 100 ms (20 Hz -> 7-9 Hz)
// and then failed: the rotation was abandoned for that cycle (goal heading) or
// until the next plan (sampled point). Robot3/robot4 logged 12-44 such
// failures per minute. A heading needs only the target's direction; TF a few
// tens of milliseconds old is sufficient, while transform_tolerance bounds how
// stale it may be before the rotation is skipped as before.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "angles/angles.h"
#include "nav2_controller/plugins/position_goal_checker.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using rcl_interfaces::msg::ParameterType;

namespace edgeai_navigation
{

class LatestTfRotationShim : public nav2_core::Controller
{
public:
  LatestTfRotationShim()
  : lp_loader_("nav2_core", "nav2_core::Controller"), primary_controller_(nullptr),
    path_updated_(false), in_rotation_(false) {}
  ~LatestTfRotationShim() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    position_goal_checker_ = std::make_unique<nav2_controller::PositionGoalChecker>();
    position_goal_checker_->initialize(parent, plugin_name_ + ".position_checker", costmap_ros);
    plugin_name_ = name;
    node_ = parent;
    auto node = parent.lock();

    tf_ = tf;
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    std::string primary_controller;
    double control_frequency;
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".angular_dist_threshold", rclcpp::ParameterValue(0.785));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".angular_disengage_threshold", rclcpp::ParameterValue(0.785 / 2.0));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".forward_sampling_distance", rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".rotate_to_heading_angular_vel", rclcpp::ParameterValue(1.8));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".max_angular_accel", rclcpp::ParameterValue(3.2));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".max_cost_threshold",
      rclcpp::ParameterValue(static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".simulate_ahead_time", rclcpp::ParameterValue(1.0));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".primary_controller", rclcpp::PARAMETER_STRING);
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".rotate_to_goal_heading", rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".rotate_to_heading_once", rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".closed_loop", rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".use_path_orientations", rclcpp::ParameterValue(false));
    // Added: maximum age of the latest TF used for the heading lookups.
    nav2_util::declare_parameter_if_not_declared(
      node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.5));

    node->get_parameter(plugin_name_ + ".angular_dist_threshold", angular_dist_threshold_);
    node->get_parameter(plugin_name_ + ".angular_disengage_threshold", angular_disengage_threshold_);
    node->get_parameter(plugin_name_ + ".forward_sampling_distance", forward_sampling_distance_);
    node->get_parameter(
      plugin_name_ + ".rotate_to_heading_angular_vel", rotate_to_heading_angular_vel_);
    node->get_parameter(plugin_name_ + ".max_angular_accel", max_angular_accel_);
    node->get_parameter(plugin_name_ + ".max_cost_threshold", max_cost_threshold_);
    node->get_parameter(plugin_name_ + ".simulate_ahead_time", simulate_ahead_time_);
    node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance_);

    primary_controller = node->get_parameter(plugin_name_ + ".primary_controller").as_string();
    node->get_parameter("controller_frequency", control_frequency);
    control_duration_ = 1.0 / control_frequency;

    node->get_parameter(plugin_name_ + ".rotate_to_goal_heading", rotate_to_goal_heading_);
    node->get_parameter(plugin_name_ + ".rotate_to_heading_once", rotate_to_heading_once_);
    node->get_parameter(plugin_name_ + ".closed_loop", closed_loop_);
    node->get_parameter(plugin_name_ + ".use_path_orientations", use_path_orientations_);

    try {
      primary_controller_ = lp_loader_.createUniqueInstance(primary_controller);
      RCLCPP_INFO(
        logger_, "Created internal controller for rotation shimming: %s of type %s",
        plugin_name_.c_str(), primary_controller.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        logger_,
        "Failed to create internal controller for rotation shimming. Exception: %s", ex.what());
      return;
    }

    primary_controller_->configure(parent, name, tf, costmap_ros);

    collision_checker_ = std::make_unique<nav2_costmap_2d::
        FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(costmap_ros->getCostmap());
  }

  void activate() override
  {
    RCLCPP_INFO(
      logger_, "Activating controller: %s of type edgeai_navigation::LatestTfRotationShim",
      plugin_name_.c_str());
    primary_controller_->activate();
    in_rotation_ = false;
    last_angular_vel_ = std::numeric_limits<double>::max();

    auto node = node_.lock();
    dyn_params_handler_ = node->add_on_set_parameters_callback(
      std::bind(&LatestTfRotationShim::dynamicParametersCallback, this, std::placeholders::_1));
    position_goal_checker_->reset();
  }

  void deactivate() override
  {
    RCLCPP_INFO(
      logger_, "Deactivating controller: %s of type edgeai_navigation::LatestTfRotationShim",
      plugin_name_.c_str());
    primary_controller_->deactivate();
    if (auto node = node_.lock()) {
      node->remove_on_set_parameters_callback(dyn_params_handler_.get());
    }
    dyn_params_handler_.reset();
  }

  void cleanup() override
  {
    RCLCPP_INFO(
      logger_, "Cleaning up controller: %s of type edgeai_navigation::LatestTfRotationShim",
      plugin_name_.c_str());
    primary_controller_->cleanup();
    primary_controller_.reset();
    position_goal_checker_.reset();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    // Rotate to goal heading when in goal xy tolerance
    if (rotate_to_goal_heading_) {
      std::lock_guard<std::mutex> lock_reinit(mutex_);

      try {
        geometry_msgs::msg::PoseStamped sampled_pt_goal = getSampledPathGoal();
        sampled_pt_goal = transformLatest(sampled_pt_goal, pose.header.frame_id);

        geometry_msgs::msg::Pose pose_tolerance;
        geometry_msgs::msg::Twist vel_tolerance;
        goal_checker->getTolerances(pose_tolerance, vel_tolerance);
        position_goal_checker_->setXYGoalTolerance(pose_tolerance.position.x);

        if (position_goal_checker_->isGoalReached(pose.pose, sampled_pt_goal.pose, velocity)) {
          double pose_yaw = tf2::getYaw(pose.pose.orientation);
          double goal_yaw = tf2::getYaw(sampled_pt_goal.pose.orientation);

          double angular_distance_to_heading = angles::shortest_angular_distance(pose_yaw, goal_yaw);

          // The goal rotation runs all the way to the goal yaw (no handover).
          auto cmd_vel = computeRotateToHeadingCommand(
            angular_distance_to_heading, pose, velocity, 0.0);
          last_angular_vel_ = cmd_vel.twist.angular.z;
          return cmd_vel;
        }
      } catch (const nav2_core::NoValidControl & e) {
        // Upstream falls through to the primary controller here, which keeps
        // tracking the path end with arcs next to the obstacle that blocked the
        // final rotation. Fail the cycle so the controller server stops the
        // robot and, if still blocked after failure_tolerance, the behavior tree
        // recovers.
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 1000,
          "SHIM_GOAL_ROTATION_BLOCKED: final heading rotation would collide; not handing"
          " over to the primary controller: %s", e.what());
        throw;
      } catch (const nav2_core::ControllerTFError &) {
        // Without a fresh transform the goal check is unknown; stop this cycle
        // (controller server holds zero velocity within failure_tolerance).
        throw;
      } catch (const std::runtime_error & e) {
        // Only an empty path reaches here; keep upstream behavior.
        RCLCPP_INFO(
          logger_,
          "Rotation Shim Controller was unable to find a goal point! what(): %s", e.what());
      }
    }

    if (path_updated_) {
      nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

      std::lock_guard<std::mutex> lock_reinit(mutex_);
      try {
        auto sampled_pt = getSampledPathPt();
        double angular_distance_to_heading;
        if (use_path_orientations_) {
          angular_distance_to_heading = angles::shortest_angular_distance(
            tf2::getYaw(pose.pose.orientation),
            tf2::getYaw(sampled_pt.pose.orientation));
        } else {
          geometry_msgs::msg::Pose sampled_pt_base =
            transformLatest(sampled_pt, costmap_ros_->getBaseFrameID()).pose;
          angular_distance_to_heading = std::atan2(
            sampled_pt_base.position.y,
            sampled_pt_base.position.x);
        }

        double angular_thresh =
          in_rotation_ ? angular_disengage_threshold_ : angular_dist_threshold_;
        if (std::abs(angular_distance_to_heading) > angular_thresh) {
          RCLCPP_DEBUG(
            logger_,
            "Robot is not within the new path's rough heading, rotating to heading...");
          in_rotation_ = true;
          // The rotation ends (handover to the primary controller) at the
          // disengage threshold.
          auto cmd_vel = computeRotateToHeadingCommand(
            angular_distance_to_heading, pose, velocity, angular_disengage_threshold_);
          last_angular_vel_ = cmd_vel.twist.angular.z;
          return cmd_vel;
        } else {
          RCLCPP_DEBUG(
            logger_,
            "Robot is at the new path's rough heading, passing to controller");
          path_updated_ = false;
        }
      } catch (const nav2_core::NoValidControl & e) {
        // Upstream hands a blocked in-place rotation to the primary controller,
        // which then tracks a path more than angular_dist_threshold off the
        // heading with a tight arc; the long tail (0.31 m behind the axle)
        // sweeps sideways into the wall that blocked the rotation (field
        // collisions 2026-12-15). Fail this cycle instead so the behavior tree
        // runs its swept-footprint recovery and replans.
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 1000,
          "SHIM_ROTATION_BLOCKED: in-place alignment would collide; not handing the"
          " unaligned path to the primary controller: %s", e.what());
        in_rotation_ = false;
        throw;
      } catch (const nav2_core::ControllerTFError &) {
        // Upstream clears path_updated_ here, so a single stale TF permanently
        // skips the start alignment and the primary controller arcs onto an
        // unaligned path. Keep the alignment pending and fail this cycle.
        throw;
      } catch (const std::runtime_error & e) {
        // Only a path shorter than two poses reaches here: nothing to align to.
        RCLCPP_INFO_THROTTLE(
          logger_, *clock_, 1000,
          "Rotation Shim Controller was unable to find a sampling point! what(): %s", e.what());
        path_updated_ = false;
      }
    }

    // If at this point, use the primary controller to path track
    in_rotation_ = false;
    auto cmd_vel = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
    last_angular_vel_ = cmd_vel.twist.angular.z;
    return cmd_vel;
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    path_updated_ = rotate_to_heading_once_ ? isGoalChanged(path) : true;
    current_path_ = path;
    primary_controller_->setPlan(path);
    position_goal_checker_->reset();
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    primary_controller_->setSpeedLimit(speed_limit, percentage);
  }

  void reset() override
  {
    last_angular_vel_ = std::numeric_limits<double>::max();
    primary_controller_->reset();
    position_goal_checker_->reset();
  }

protected:
  geometry_msgs::msg::PoseStamped getSampledPathPt()
  {
    if (current_path_.poses.size() < 2) {
      throw nav2_core::ControllerException(
              "Path is too short to find a valid sampled path point for rotation.");
    }

    geometry_msgs::msg::Pose start = current_path_.poses.front().pose;
    double dx, dy;

    // Find the first point at least sampling distance away
    for (unsigned int i = 1; i != current_path_.poses.size(); i++) {
      dx = current_path_.poses[i].pose.position.x - start.position.x;
      dy = current_path_.poses[i].pose.position.y - start.position.y;
      if (hypot(dx, dy) >= forward_sampling_distance_) {
        current_path_.poses[i].header.frame_id = current_path_.header.frame_id;
        return current_path_.poses[i];
      }
    }

    auto goal = current_path_.poses.back();
    goal.header.frame_id = current_path_.header.frame_id;
    return goal;
  }

  geometry_msgs::msg::PoseStamped getSampledPathGoal()
  {
    if (current_path_.poses.empty()) {
      throw nav2_core::InvalidPath("Path is empty - cannot find a goal point");
    }

    auto goal = current_path_.poses.back();
    goal.header.frame_id = current_path_.header.frame_id;
    return goal;
  }

  // Changed: transform with the latest available TF (zero stamp), bounded by
  // transform_tolerance, instead of waiting up to 0.1 s for TF at now().
  geometry_msgs::msg::PoseStamped transformLatest(
    geometry_msgs::msg::PoseStamped pt, const std::string & target_frame)
  {
    if (pt.header.frame_id == target_frame) {
      return pt;
    }
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_->lookupTransform(target_frame, pt.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      throw nav2_core::ControllerTFError(
              std::string("Failed to transform pose to ") + target_frame + ": " + ex.what());
    }
    const double age = (clock_->now() - rclcpp::Time(transform.header.stamp, clock_->get_clock_type()))
      .seconds();
    if (age > transform_tolerance_) {
      throw nav2_core::ControllerTFError(
              "Latest TF to " + target_frame + " is " + std::to_string(age) +
              " s old (transform_tolerance " + std::to_string(transform_tolerance_) + " s)");
    }
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(pt, out, transform);
    return out;
  }

  geometry_msgs::msg::TwistStamped computeRotateToHeadingCommand(
    const double & angular_distance_to_heading,
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    const double & handover_angle)
  {
    auto current = closed_loop_ ? velocity.angular.z : last_angular_vel_;
    if (current == std::numeric_limits<double>::max()) {
      current = 0.0;
    }

    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header = pose.header;
    const double sign = angular_distance_to_heading > 0.0 ? 1.0 : -1.0;
    const double angular_vel = sign * rotate_to_heading_angular_vel_;
    const double & dt = control_duration_;
    const double min_feasible_angular_speed = current - max_angular_accel_ * dt;
    const double max_feasible_angular_speed = current + max_angular_accel_ * dt;
    cmd_vel.twist.angular.z =
      std::clamp(angular_vel, min_feasible_angular_speed, max_feasible_angular_speed);

    // Check if we need to slow down to avoid overshooting
    double max_vel_to_stop = std::sqrt(2 * max_angular_accel_ * fabs(angular_distance_to_heading));
    if (fabs(cmd_vel.twist.angular.z) > max_vel_to_stop) {
      cmd_vel.twist.angular.z = sign * max_vel_to_stop;
    }

    isCollisionFree(cmd_vel, std::fabs(angular_distance_to_heading) - handover_angle, pose);
    return cmd_vel;
  }

  // Changed from upstream, which compared the *signed* turned angle with the
  // remaining rotation (so one turn direction was barely checked) and always
  // used angular_dist_threshold_, leaving the final goal rotation below 45 deg
  // unchecked. Here the unsigned rotation is simulated up to the yaw where the
  // shim stops rotating, and that last yaw is always checked.
  void isCollisionFree(
    const geometry_msgs::msg::TwistStamped & cmd_vel,
    const double & remaining_rotation,
    const geometry_msgs::msg::PoseStamped & pose)
  {
    const double initial_yaw = tf2::getYaw(pose.pose.orientation);
    const double rate = cmd_vel.twist.angular.z;
    const double limit = std::max(0.0, remaining_rotation);
    double simulated_time = 0.0;
    double footprint_cost = 0.0;

    while (simulated_time < simulate_ahead_time_ && rate != 0.0) {
      simulated_time += control_duration_;
      double turned = std::fabs(rate) * simulated_time;
      const bool last = turned >= limit;
      if (last) {
        turned = limit;
      }
      const double yaw = initial_yaw + std::copysign(turned, rate);

      using namespace nav2_costmap_2d;  // NOLINT
      footprint_cost = collision_checker_->footprintCostAtPose(
        pose.pose.position.x, pose.pose.position.y,
        yaw, costmap_ros_->getRobotFootprint());

      if (footprint_cost == static_cast<double>(NO_INFORMATION) &&
        costmap_ros_->getLayeredCostmap()->isTrackingUnknown())
      {
        throw nav2_core::NoValidControl(
                "RotationShimController detected a potential collision ahead!");
      }

      if (footprint_cost >= max_cost_threshold_) {
        throw nav2_core::NoValidControl("RotationShimController detected collision ahead!");
      }
      if (last) {
        break;
      }
    }
  }

  bool isGoalChanged(const nav_msgs::msg::Path & path)
  {
    // Return true if rotating or if the current path is empty
    if (in_rotation_ || current_path_.poses.empty()) {
      return true;
    }

    // Check if the last pose of the current and new paths differ
    return current_path_.poses.back().pose != path.poses.back().pose;
  }

  rcl_interfaces::msg::SetParametersResult
  dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    std::lock_guard<std::mutex> lock_reinit(mutex_);

    for (auto parameter : parameters) {
      const auto & type = parameter.get_type();
      const auto & name = parameter.get_name();

      if (type == ParameterType::PARAMETER_DOUBLE) {
        if (name == plugin_name_ + ".angular_dist_threshold") {
          angular_dist_threshold_ = parameter.as_double();
        } else if (name == plugin_name_ + ".forward_sampling_distance") {
          forward_sampling_distance_ = parameter.as_double();
        } else if (name == plugin_name_ + ".rotate_to_heading_angular_vel") {
          rotate_to_heading_angular_vel_ = parameter.as_double();
        } else if (name == plugin_name_ + ".max_angular_accel") {
          max_angular_accel_ = parameter.as_double();
        } else if (name == plugin_name_ + ".simulate_ahead_time") {
          simulate_ahead_time_ = parameter.as_double();
        } else if (name == plugin_name_ + ".max_cost_threshold") {
          max_cost_threshold_ = parameter.as_double();
        } else if (name == plugin_name_ + ".transform_tolerance") {
          transform_tolerance_ = parameter.as_double();
        }
      } else if (type == ParameterType::PARAMETER_BOOL) {
        if (name == plugin_name_ + ".rotate_to_goal_heading") {
          rotate_to_goal_heading_ = parameter.as_bool();
        } else if (name == plugin_name_ + ".rotate_to_heading_once") {
          rotate_to_heading_once_ = parameter.as_bool();
        } else if (name == plugin_name_ + ".closed_loop") {
          closed_loop_ = parameter.as_bool();
        } else if (name == plugin_name_ + ".use_path_orientations") {
          use_path_orientations_ = parameter.as_bool();
        }
      }
    }

    result.successful = true;
    return result;
  }

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  rclcpp::Logger logger_ {rclcpp::get_logger("LatestTfRotationShim")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  collision_checker_;

  pluginlib::ClassLoader<nav2_core::Controller> lp_loader_;
  nav2_core::Controller::Ptr primary_controller_;
  bool path_updated_;
  nav_msgs::msg::Path current_path_;
  double forward_sampling_distance_, angular_dist_threshold_, angular_disengage_threshold_;
  double rotate_to_heading_angular_vel_, max_angular_accel_;
  double control_duration_, simulate_ahead_time_;
  double max_cost_threshold_;
  double transform_tolerance_ {0.5};
  bool rotate_to_goal_heading_, in_rotation_, rotate_to_heading_once_;
  bool closed_loop_;
  bool use_path_orientations_;
  double last_angular_vel_ = std::numeric_limits<double>::max();

  std::mutex mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;
  std::unique_ptr<nav2_controller::PositionGoalChecker> position_goal_checker_;
};

}  // namespace edgeai_navigation

PLUGINLIB_EXPORT_CLASS(edgeai_navigation::LatestTfRotationShim, nav2_core::Controller)
