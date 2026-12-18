#pragma once

#include <string>
#include "behaviortree_cpp/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"

namespace edgeai_navigation
{
// Nav2 1.3.x DriveOnHeadingAction reads its ports only on the first tick
// (`initalized_`), so a tree reused across goals keeps sending the first
// distance it ever saw. Field logs (2026-12-15) showed the recovery selector's
// later distances ignored: escape_occupied rejected them as invalid input
// (code 724) and plain drives "succeeded" without moving. This node has the
// same ports as the 1.3.10 node (whose goal has no disable_collision_checks)
// but re-reads them every time a new goal is sent.
class FreshDriveOnHeading : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::DriveOnHeading>
{
  using Action = nav2_msgs::action::DriveOnHeading;
  using ActionResult = Action::Result;

public:
  FreshDriveOnHeading(
    const std::string & xml_tag_name, const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : nav2_behavior_tree::BtActionNode<Action>(xml_tag_name, action_name, conf) {}

  void on_tick() override
  {
    double distance = 0.15, speed = 0.025, time_allowance = 10.0;
    getInput("dist_to_travel", distance);
    getInput("speed", speed);
    getInput("time_allowance", time_allowance);
    goal_.target.x = distance;
    goal_.target.y = 0.0;
    goal_.target.z = 0.0;
    goal_.speed = speed;
    goal_.time_allowance = rclcpp::Duration::from_seconds(time_allowance);
  }

  BT::NodeStatus on_success() override
  {
    setOutput("error_code_id", ActionResult::NONE);
    return BT::NodeStatus::SUCCESS;
  }
  BT::NodeStatus on_aborted() override
  {
    setOutput("error_code_id", result_.result->error_code);
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus on_cancelled() override
  {
    setOutput("error_code_id", ActionResult::NONE);
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<double>("dist_to_travel", 0.15, "Distance to travel"),
      BT::InputPort<double>("speed", 0.025, "Speed at which to travel"),
      BT::InputPort<double>("time_allowance", 10.0, "Allowed time for driving on heading"),
      BT::OutputPort<ActionResult::_error_code_type>("error_code_id", "The drive on heading behavior server error code")
    });
  }
};
}  // namespace edgeai_navigation
