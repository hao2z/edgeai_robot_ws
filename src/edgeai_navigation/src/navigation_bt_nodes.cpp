#include <chrono>
#include <cstring>
#include <memory>
#include <optional>
#include <set>
#include <tuple>
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/control_node.h"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "recovery_geometry.hpp"
#include "recovery_history.hpp"
#include "recovery_tf_timing.hpp"
#include "optional_peer_action.hpp"
#include "fresh_drive_on_heading.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "std_msgs/msg/string.hpp"
#include "nlohmann/json.hpp"
#include "angles/angles.h"

namespace edgeai_navigation
{
// Retry actual navigation after each successful yield. Only a failed yield
// releases this branch to the remaining recovery choices.
class NavigateAfterYield : public BT::ControlNode
{
public:
  NavigateAfterYield(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    if(childrenCount()!=2) {throw BT::RuntimeError("NavigateAfterYield requires yield and navigation children");}
    setStatus(BT::NodeStatus::RUNNING);
    const auto result=children_nodes_[current_]->executeTick();
    if(result==BT::NodeStatus::RUNNING) {return result;}
    const bool yielding=current_==0;
    haltChildren();
    if(yielding && result==BT::NodeStatus::FAILURE) {current_=0;return BT::NodeStatus::FAILURE;}
    if(!yielding && result==BT::NodeStatus::SUCCESS) {current_=0;return BT::NodeStatus::SUCCESS;}
    current_=yielding?1:0;
    return BT::NodeStatus::RUNNING;
  }
  void halt() override {current_=0;BT::ControlNode::halt();}
private:
  size_t current_=0;
};

// Unlike generic retry, stop as soon as the selector has no candidates left.
class RetryRecovery : public BT::DecoratorNode
{
public:
  RetryRecovery(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config) {}
  static BT::PortsList providedPorts()
  {return {BT::InputPort<int>("num_attempts", 30, "Maximum failed actions"),
    BT::InputPort<int>("max_total_attempts", 90, "Hard cap even when measured progress refreshes the budget"),
    BT::InputPort<bool>("exhausted", false, "Selector has no remaining candidates"),
    BT::InputPort<bool>("made_progress", false, "Measured progress refreshes the failed-action budget")};}
  BT::NodeStatus tick() override
  {
    if (status() == BT::NodeStatus::IDLE) {attempts_ = 0; total_ = 0;}
    setStatus(BT::NodeStatus::RUNNING);
    const auto result = child_node_->executeTick();
    if (result == BT::NodeStatus::RUNNING) {return result;}
    const bool exhausted = getInput<bool>("exhausted").value();
    resetChild();
    if (result == BT::NodeStatus::SUCCESS) {return result;}
    if (getInput<bool>("made_progress").value()) {attempts_ = 0;}
    if (exhausted || ++total_ >= getInput<int>("max_total_attempts").value() ||
      ++attempts_ >= getInput<int>("num_attempts").value()) {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
private:
  int attempts_ = 0, total_ = 0;
};

class PublishActivePath : public BT::DecoratorNode
{
  using Path = nav_msgs::msg::Path;
public:
  PublishActivePath(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config), node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    const std::string ns = node_->get_namespace();
    if (ns != "/") {
      publisher_ = node_->create_publisher<Path>("/cooperative_rescue/active_path" + ns, 1);
    }
  }
  static BT::PortsList providedPorts() {return {BT::InputPort<Path>("path")};}

  BT::NodeStatus tick() override
  {
    setStatus(BT::NodeStatus::RUNNING);
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {
      clearPath();
      resetChild();
      return result;
    }
    if (publisher_ && publisher_->get_subscription_count() > 0) {
      const auto now = node_->now();
      if (!published_ || now < *published_ || (now - *published_).seconds() >= 1.0) {
        Path path;
        if (getInput("path", path) && !path.poses.empty()) {
          path.header.stamp = now;
          publisher_->publish(path);
          published_ = now;
        }
      }
    }
    return result;
  }

  void halt() override
  {
    clearPath();
    BT::DecoratorNode::halt();
  }

private:
  void clearPath()
  {
    if (published_) {
      Path empty;
      empty.header.stamp = node_->now();
      publisher_->publish(empty);
      published_.reset();
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Path>::SharedPtr publisher_;
  std::optional<rclcpp::Time> published_;
};

class InvalidatePath : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts() {return {BT::OutputPort<nav_msgs::msg::Path>("path")};}
  BT::NodeStatus tick() override
  {setOutput("path", nav_msgs::msg::Path{}); return BT::NodeStatus::SUCCESS;}
};

class PathNearRobot : public BT::ConditionNode
{
public:
  PathNearRobot(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config), tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")) {}
  static BT::PortsList providedPorts()
  {return {BT::InputPort<nav_msgs::msg::Path>("path"), BT::InputPort<double>("max_distance", .25, "Path deviation limit"), BT::InputPort<std::string>("robot_frame", "base_footprint", "Robot axle frame")};}
  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty()) {return BT::NodeStatus::FAILURE;}
    try {
      auto pose = tf_->lookupTransform(path.header.frame_id, getInput<std::string>("robot_frame").value(), tf2::TimePointZero);
      double distance = INFINITY;
      for (const auto & p : path.poses) {
        distance = std::min(distance, std::hypot(p.pose.position.x - pose.transform.translation.x,
            p.pose.position.y - pose.transform.translation.y));
      }
      return distance <= getInput<double>("max_distance").value() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    } catch (const tf2::TransformException &) {return BT::NodeStatus::FAILURE;}
  }
private:
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

class PlannerStartOccupied : public BT::ConditionNode
{
public:
  using BT::ConditionNode::ConditionNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<uint16_t>("error_code")};}
  BT::NodeStatus tick() override
  {auto error = getInput<uint16_t>("error_code"); return error && error.value() == 205 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;}
};

// Native translation actions otherwise wait for their entire action allowance.
// Reuse the navigator's TF buffer: no extra subscriptions or worker threads.
class RecoveryMotionProgress : public BT::DecoratorNode
{
public:
  RecoveryMotionProgress(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config), node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("robot_frame"), BT::InputPort<std::string>("odom_frame"),
      BT::InputPort<double>("timeout_s"), BT::InputPort<double>("distance_m")};
  }
  BT::NodeStatus tick() override
  {
    const double timeout = getInput<double>("timeout_s").value();
    const double distance = getInput<double>("distance_m").value();
    if (!std::isfinite(timeout) || timeout <= 0. || !std::isfinite(distance) || distance <= 0.) {
      throw BT::RuntimeError("Invalid RecoveryMotionProgress settings");
    }
    const double now = node_->now().seconds();
    if (status() == BT::NodeStatus::IDLE) {anchor_.reset(); last_progress_ = now;}
    setStatus(BT::NodeStatus::RUNNING);
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {resetChild(); return result;}
    try {
      const auto t = tf_->lookupTransform(getInput<std::string>("odom_frame").value(),
        getInput<std::string>("robot_frame").value(), tf2::TimePointZero);
      const RecoveryPose pose{t.transform.translation.x, t.transform.translation.y, 0.};
      if (!anchor_ || now < last_progress_ ||
        std::hypot(pose.x - anchor_->x, pose.y - anchor_->y) >= distance) {
        anchor_ = pose; last_progress_ = now;
      }
    } catch (const tf2::TransformException &) {
      // Action server owns TF availability checks; absence is not measured immobility.
      anchor_.reset(); last_progress_ = now;
    }
    if (anchor_ && now - last_progress_ >= timeout) {
      RCLCPP_WARN(node_->get_logger(), "RECOVERY_NO_PROGRESS: translation below %.3f m for %.2f ROS seconds; switching candidate",
        distance, timeout);
      resetChild(); return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::optional<RecoveryPose> anchor_;
  double last_progress_ = 0.;
};

class SelectRecovery : public BT::StatefulActionNode
{
  struct AttemptState
  {
    std::optional<uint64_t> progress_epoch;
    std::optional<geometry_msgs::msg::PoseStamped> goal;
    RecoveryHistory history, unchecked_history;
    AdaptiveRecovery adaptive;
    std::optional<RecoveryPose> progress_pose;
  };

public:
  SelectRecovery(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config), node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {
    if (!node_->has_parameter("recovery_robot_names")) {
      node_->declare_parameter("recovery_robot_names", std::vector<std::string>{});
    }
    if (!config.blackboard->get("recovery_attempt_state", attempts_)) {
      attempts_ = std::make_shared<AttemptState>();
      config.blackboard->set("recovery_attempt_state", attempts_);
    }
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options; options.callback_group = group_;
    map_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>("recovery_costmap/costmap_raw", 1,
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {map_ = msg;}, options);
    footprint_sub_ = node_->create_subscription<geometry_msgs::msg::PolygonStamped>("recovery_costmap/published_footprint", 1,
      [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {footprint_ = msg;}, options);
    rpp_sub_ = node_->create_subscription<std_msgs::msg::String>("navigation/rpp_tracking", rclcpp::SensorDataQoS(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try {
          auto parsed = nlohmann::json::parse(msg->data);
          if (!parsed.is_object()) {return;}
          (void)parsed.value<double>("stamp", -100.); (void)parsed.value<uint64_t>("progress_epoch", 0);
          (void)parsed.value<std::string>("frame", ""); (void)parsed.value<std::string>("goal_frame", "");
          (void)parsed.value<std::string>("controller", "");
          (void)parsed.value<double>("goal_x", -100.); (void)parsed.value<double>("goal_y", -100.);
          (void)parsed.value<double>("carrot_x", 0.); (void)parsed.value<double>("carrot_y", 0.);
          (void)parsed.value<bool>("allow_reversing", false); rpp_ = std::move(parsed);
        } catch (const nlohmann::json::exception &) {rpp_ = nlohmann::json::object();}
      }, options);
    const auto actual_text = getInput<std::string>("actual_footprint").value();
    if (actual_text != "[]") {nav2_costmap_2d::makeFootprintFromString(actual_text, actual_);}
    path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("recovery_candidate_path", 1);
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("robot_frame", "base_footprint", "Axle frame"),
      BT::InputPort<std::string>("distances"),
      BT::InputPort<std::string>("angles"),
      BT::InputPort<double>("max_distance"), BT::InputPort<double>("max_angle"),
      BT::InputPort<uint16_t>("planner_error"),
      BT::InputPort<double>("retry_progress_m", .03, "Measured displacement before retrying a motion at a new position"),
      BT::InputPort<double>("retry_progress_rad", .08, "Measured rotation before retry at a new heading"),
      BT::InputPort<double>("adaptive_progress_m", .005, "Minimum measured directional translation"),
      BT::InputPort<double>("adaptive_progress_rad", .05, "Minimum measured directional rotation"),
      BT::InputPort<double>("adaptive_contact_tolerance_m2", .00005, "Contact area noise tolerance"),
      BT::InputPort<double>("adaptive_cost_tolerance", .01, "Normalized endpoint cost noise tolerance"),
      BT::InputPort<double>("contact_weight", 100., "Penalty per square metre of endpoint obstacle overlap"),
      BT::InputPort<double>("continuation_bonus", .10, "Prefer preserving measured non-worsening motion"),
      BT::InputPort<double>("reverse_penalty", .20, "Discourage immediately undoing useful motion"),
      BT::InputPort<unsigned>("max_same_direction", 3, "Bound continuous same-direction recovery actions"),
      BT::InputPort<bool>("unchecked", false, "Final fallback bypasses swept-footprint rejection only"),
      BT::InputPort<double>("unchecked_distance", .10, "Final fallback translation"),
      BT::InputPort<double>("unchecked_angle", .35, "Final fallback rotation"),
      BT::InputPort<bool>("self_yield_only", false, "Select a translation away from the confirmed blocking peer"),
      BT::InputPort<std::string>("occupied_distances"),
      BT::InputPort<std::string>("occupied_angles"),
      BT::InputPort<double>("max_age", .35, "Maximum map/footprint/pose age"),
      BT::InputPort<double>("tf_max_age", 2.0, "Maximum robot TF age in seconds"),
      BT::InputPort<double>("tf_future_tolerance", .5, "Allowed robot TF timestamp lead in seconds"),
      BT::InputPort<double>("tf_wait_timeout", 3.0, "Wall time allowed to await usable TF"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::string>("controller_id", "", "Expected RPP feedback source"),
      BT::InputPort<std::string>("actual_footprint", "[]", "Unpadded physical body from runtime config"),
      BT::OutputPort<bool>("made_progress"), BT::OutputPort<bool>("exhausted"), BT::OutputPort<std::string>("kind"), BT::OutputPort<double>("distance"), BT::OutputPort<double>("angle")};
  }
  BT::NodeStatus onStart() override
  {setOutput("made_progress", false); setOutput("exhausted", false); started_ = std::chrono::steady_clock::now(); return onRunning();}
  BT::NodeStatus onRunning() override
  {
    executor_.spin_some();
    const double max_age = getInput<double>("max_age").value();
    auto fresh = [&](const builtin_interfaces::msg::Time & stamp) {
        const double age = (node_->now() - rclcpp::Time(stamp)).seconds();
        return age >= 0.0 && age <= max_age;
      };
    if (!map_ || !footprint_ || !fresh(map_->header.stamp) || !fresh(footprint_->header.stamp)) {return waiting();}
    if (map_->metadata.resolution <= 0 || map_->metadata.size_x == 0 || map_->metadata.size_y == 0 ||
      map_->data.size() != static_cast<size_t>(map_->metadata.size_x) * map_->metadata.size_y)
    {return BT::NodeStatus::FAILURE;}
    try {
      const auto robot_frame = getInput<std::string>("robot_frame").value();
      const auto current = tf_->lookupTransform(map_->header.frame_id, robot_frame, tf2::TimePointZero);
      RecoveryTfTiming timing;
      timing.max_age = getInput<double>("tf_max_age").value();
      timing.future_tolerance = getInput<double>("tf_future_tolerance").value();
      if (!timing.fresh((node_->now() - rclcpp::Time(current.header.stamp)).seconds())) {return waiting(true);}
      const auto old = tf_->lookupTransform(footprint_->header.frame_id, robot_frame,
        rclcpp::Time(footprint_->header.stamp));
      const double yaw = tf2::getYaw(old.transform.rotation), c = std::cos(yaw), s = std::sin(yaw);
      Polygon body;
      for (const auto & point : footprint_->polygon.points) {
        geometry_msgs::msg::Point local;
        const double dx = point.x - old.transform.translation.x, dy = point.y - old.transform.translation.y;
        local.x = c * dx + s * dy; local.y = -s * dx + c * dy; body.push_back(local);
      }
      const auto & m = map_->metadata;
      nav2_costmap_2d::Costmap2D grid(m.size_x, m.size_y, m.resolution, m.origin.position.x, m.origin.position.y, 255);
      std::memcpy(grid.getCharMap(), map_->data.data(), map_->data.size());
      const RecoveryPose pose{current.transform.translation.x, current.transform.translation.y,
        tf2::getYaw(current.transform.rotation)};
      geometry_msgs::msg::PoseStamped goal;
      getInput("goal", goal);
      const auto & previous = attempts_->goal;
      auto & history = getInput<bool>("unchecked").value() ? attempts_->unchecked_history : attempts_->history;
      auto & progress_epoch = attempts_->progress_epoch;
      if (!previous || goal.header.frame_id != previous->header.frame_id ||
        std::hypot(goal.pose.position.x - previous->pose.position.x, goal.pose.position.y - previous->pose.position.y) > .1 ||
        std::abs(angles::shortest_angular_distance(tf2::getYaw(previous->pose.orientation), tf2::getYaw(goal.pose.orientation))) > .35)
      {
        attempts_->history.clear(); attempts_->unchecked_history.clear(); attempts_->adaptive.clear(); attempts_->goal = goal; progress_epoch.reset(); attempts_->progress_pose = pose;
      }
      const double retry_progress = getInput<double>("retry_progress_m").value();
      if (!std::isfinite(retry_progress) || retry_progress <= 0.) {
        throw std::runtime_error("retry_progress_m must be finite and positive");
      }
      if (!attempts_->progress_pose) {attempts_->progress_pose = pose;}
      if (std::hypot(pose.x - attempts_->progress_pose->x,
        pose.y - attempts_->progress_pose->y) >= retry_progress) {
        setOutput("made_progress", true);
        attempts_->progress_pose = pose;
      }
      const double rpp_age = node_->now().seconds() - rpp_.value("stamp", -100.);
      const bool rpp_current = rpp_.is_object() && rpp_age >= 0.0 && rpp_age <= 2.0 &&
        (getInput<std::string>("controller_id").value().empty() ||
        rpp_.value("controller", "") == getInput<std::string>("controller_id").value()) &&
        rpp_.value("goal_frame", "") == goal.header.frame_id &&
        std::hypot(rpp_.value("goal_x", -100.) - goal.pose.position.x,
        rpp_.value("goal_y", -100.) - goal.pose.position.y) <= .15;
      if (rpp_current) {
        const auto epoch = rpp_.value<uint64_t>("progress_epoch", 0);
        if (progress_epoch && epoch > *progress_epoch) {
          RCLCPP_INFO(node_->get_logger(), "RECOVERY_HISTORY_RESET: sustained measured RPP tracking; previous attempts %zu", history.size());
          attempts_->history.clear(); attempts_->unchecked_history.clear(); attempts_->adaptive.clear();
        }
        progress_epoch = epoch;
      }
      const bool reference = rpp_current && rpp_.value("frame", "") == map_->header.frame_id &&
        rpp_.contains("carrot_x") && rpp_.contains("carrot_y");
      const bool self_yield = getInput<bool>("self_yield_only").value();
      const auto peers = self_yield ? peerPoses(robot_frame, map_->header.frame_id, max_age) :
        std::vector<RecoveryPose>{};
      if (self_yield && peers.empty()) {return BT::NodeStatus::FAILURE;}
      const auto nearest_peer = [&peers](const RecoveryPose & point) {
          double distance = INFINITY;
          for (const auto & peer : peers) {
            distance = std::min(distance, std::hypot(point.x - peer.x, point.y - peer.y));
          }
          return distance;
        };
      const double initial_peer_clearance = nearest_peer(pose);
      const auto overlap = occupiedOverlap(grid, body, pose);
      const bool occupied = recoveryStartOccupied(grid, body, pose, overlap);
      auto & adaptive = attempts_->adaptive;
      const bool unchecked = getInput<bool>("unchecked").value();
      const double retry_angle = getInput<double>("retry_progress_rad").value();
      const unsigned continuation_limit = getInput<unsigned>("max_same_direction").value();
      if (adaptive.pose) {
        const auto before = occupiedOverlap(grid, body, *adaptive.pose);
        if (before.valid && overlap.valid) {
          adaptive.observe(pose, before.area, overlap.area,
            footprintPreference(grid, body, *adaptive.pose), footprintPreference(grid, body, pose),
            getInput<double>("adaptive_progress_m").value(), getInput<double>("adaptive_progress_rad").value(),
            getInput<double>("adaptive_contact_tolerance_m2").value(), getInput<double>("adaptive_cost_tolerance").value());
        } else {adaptive.progress = false;}
        if (adaptive.progress) {
          RCLCPP_INFO(node_->get_logger(), "RECOVERY_PROGRESS: %s %.3f; contact %.6f -> %.6f; consecutive %u",
            adaptive.motion->kind.c_str(), adaptive.motion->amount, before.area, overlap.area, adaptive.consecutive);
        }
      }

      if (!unchecked && occupied && actual_.size() < 3) {
        RCLCPP_WARN(node_->get_logger(), "RECOVERY_NO_SAFE_MOTION: actual footprint unavailable");
        return BT::NodeStatus::FAILURE;
      }
      const auto planner_error = getInput<uint16_t>("planner_error");
      const bool occupied_start = occupied || (planner_error && planner_error.value() == 205);
      std::vector<RecoveryMotion> candidates;
      for (const auto distance : BT::convertFromString<std::vector<double>>(
          getInput<std::string>(occupied_start ? "occupied_distances" : "distances").value())) {
        if (!std::isfinite(distance) || distance <= 0.0 || distance > getInput<double>("max_distance").value()) {
          throw std::runtime_error("Recovery translation exceeds configured bounds");
        }
        candidates.push_back({"backup", distance}); candidates.push_back({"forward", distance});
      }
      if (!self_yield) {
        for (const auto angle : BT::convertFromString<std::vector<double>>(
            getInput<std::string>(occupied_start ? "occupied_angles" : "angles").value())) {
          if (!std::isfinite(angle) || angle <= 0.0 || angle > getInput<double>("max_angle").value()) {throw std::runtime_error("Recovery rotation exceeds configured bounds");}
          candidates.push_back({"spin", angle}); candidates.push_back({"spin", -angle});
        }
      }
      if (unchecked) {
        const double distance = getInput<double>("unchecked_distance").value();
        const double angle = getInput<double>("unchecked_angle").value();
        if (!(distance > 0 && distance <= getInput<double>("max_distance").value() &&
          angle > 0 && angle <= getInput<double>("max_angle").value())) {
          throw std::runtime_error("Unchecked recovery exceeds configured bounds");
        }
        candidates = {{"backup", distance}, {"forward", distance}, {"spin", angle}, {"spin", -angle}};
      }
      std::optional<RecoveryMotion> best; double best_score = -INFINITY;
      bool best_connection = false;
      for (const auto & motion : candidates) {
        if (adaptive.continuationLimited(motion, continuation_limit)) {continue;}
        if (history.tried(pose, motion, retry_progress, retry_angle) &&
          !(adaptive.progress && adaptive.motion &&
          AdaptiveRecovery::direction(motion) == AdaptiveRecovery::direction(*adaptive.motion))) {continue;}
        const auto end = advanced(pose, motion, 1.0);
        if (self_yield && nearest_peer(end) <= initial_peer_clearance) {continue;}
        if (!unchecked && (occupied ? !occupiedEscapeFree(grid, actual_, body, pose, motion, overlap) :
          !motionFree(grid, body, pose, motion))) {continue;}
        const bool connection = reference && rppConnectionFree(grid, body, end,
          rpp_["carrot_x"].get<double>(), rpp_["carrot_y"].get<double>(), rpp_.value("allow_reversing", false));
        const double adaptive_score = adaptive.preference(motion, continuation_limit,
          getInput<double>("continuation_bonus").value(), getInput<double>("reverse_penalty").value());
        const double endpoint_preference = footprintPreference(grid, body, end);
        const auto end_overlap = occupied || unchecked ? occupiedOverlap(grid, body, end) : OccupancyOverlap{};
        const double contact_penalty = end_overlap.valid ? end_overlap.area * getInput<double>("contact_weight").value() : 1.;
        const double score = endpoint_preference + adaptive_score - contact_penalty + (motion.kind == "spin" ? 0.0 : .02) +
          (motion.kind == "backup" ? .01 : 0.0) + std::abs(motion.amount) * .01;
        if (!best || std::make_tuple(connection, score) >
          std::make_tuple(best_connection, best_score))
        {
          best = motion; best_score = score; best_connection = connection;
        }
      }
      if (!best) {
        setOutput("exhausted", true);
        RCLCPP_WARN(node_->get_logger(), "RECOVERY_NO_SAFE_MOTION: no untried swept-footprint candidate");
        return BT::NodeStatus::FAILURE;
      }
      history.add(pose, *best);
      adaptive.selected(pose, *best);
      if (self_yield) {
        RCLCPP_INFO(node_->get_logger(), "RECOVERY_SELF_YIELD: %s %.3f m",
          best->kind.c_str(), best->amount);
      }
      setOutput("kind", unchecked ? std::string(best->kind == "spin" ? "unchecked_spin" : "unchecked") : occupied ? std::string(best->kind == "spin" ? "occupied_spin" : "occupied") : best->kind);
      setOutput("distance", best->kind == "spin" ? 0.0 : ((occupied || unchecked) && best->kind == "backup" ? -best->amount : best->amount));
      setOutput("angle", best->kind == "spin" ? best->amount : 0.0);
      nav_msgs::msg::Path path; path.header = map_->header; path.header.stamp = node_->now();
      for (int i = 0; i <= 20; ++i) {
        const auto point = advanced(pose, *best, i / 20.0); geometry_msgs::msg::PoseStamped p; p.header = path.header;
        p.pose.position.x = point.x; p.pose.position.y = point.y;
        p.pose.orientation.z = std::sin(point.yaw / 2); p.pose.orientation.w = std::cos(point.yaw / 2);
        path.poses.push_back(p);
      }
      path_pub_->publish(path);
      RCLCPP_INFO(node_->get_logger(), "RECOVERY_SELECTED: %s %s %.3f; history %zu; RPP short-arc %s; map age %.3f s",
        unchecked ? "unchecked_adaptive" : occupied ? (poseFree(grid, actual_, pose) ? "padding_escape" : "body_overlap_escape") : "free", best->kind.c_str(), best->amount, history.size(),
        !reference ? "unavailable" : best_connection ? "clear" : "blocked",
        (node_->now() - rclcpp::Time(map_->header.stamp)).seconds());
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException &) {return waiting(true);}
  }
  void onHalted() override {}
private:
  std::vector<RecoveryPose> peerPoses(const std::string & robot_frame,
    const std::string & frame, double max_age)
  {
    std::vector<RecoveryPose> peers;
    const auto robots = node_->get_parameter("recovery_robot_names").as_string_array();
    for (const auto & robot : robots) {
      const auto peer_frame = robot + "/base_footprint";
      if (peer_frame == robot_frame) {continue;}
      try {
        const auto peer = tf_->lookupTransform(frame, peer_frame, tf2::TimePointZero);
        const double age = (node_->now() - rclcpp::Time(peer.header.stamp)).seconds();
        const auto & p = peer.transform.translation;
        if (age >= 0.0 && age <= max_age) {peers.push_back({p.x, p.y, 0.0});}
      } catch (const tf2::TransformException &) {
        // A late-joining vehicle need not have a map transform yet.
      }
    }
    return peers;
  }

  BT::NodeStatus waiting(bool tf = false)
  {
    const double timeout = tf ? getInput<double>("tf_wait_timeout").value() : .6;
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count() < timeout) {return BT::NodeStatus::RUNNING;}
    RCLCPP_WARN(node_->get_logger(), "RECOVERY_NO_SAFE_MOTION: fresh local map, footprint or paired TF unavailable");
    return BT::NodeStatus::FAILURE;
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rpp_sub_;
  nlohmann::json rpp_ = nlohmann::json::object();
  Polygon actual_;
  nav2_msgs::msg::Costmap::ConstSharedPtr map_;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr footprint_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  std::chrono::steady_clock::time_point started_;
  std::shared_ptr<AttemptState> attempts_;
};
}  // namespace edgeai_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<edgeai_navigation::RetryRecovery>("RetryRecovery");
  factory.registerNodeType<edgeai_navigation::NavigateAfterYield>("NavigateAfterYield");
  factory.registerNodeType<edgeai_navigation::OptionalPeerAction>("OptionalPeerAction");
  factory.registerNodeType<edgeai_navigation::InvalidatePath>("InvalidatePath");
  factory.registerNodeType<edgeai_navigation::PublishActivePath>("PublishActivePath");
  factory.registerNodeType<edgeai_navigation::PathNearRobot>("PathNearRobot");
  factory.registerNodeType<edgeai_navigation::PlannerStartOccupied>("PlannerStartOccupied");
  factory.registerNodeType<edgeai_navigation::SelectRecovery>("SelectRecovery");
  factory.registerNodeType<edgeai_navigation::RecoveryMotionProgress>("RecoveryMotionProgress");
  // Default server "drive_on_heading"; escape nodes override it with server_name.
  factory.registerBuilder<edgeai_navigation::FreshDriveOnHeading>("FreshDriveOnHeading",
    [](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<edgeai_navigation::FreshDriveOnHeading>(name, "drive_on_heading", config);
    });
}
