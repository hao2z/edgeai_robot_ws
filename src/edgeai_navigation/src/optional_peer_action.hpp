#pragma once

#include <chrono>
#include <memory>
#include <string>
#include "behaviortree_cpp/action_node.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace edgeai_navigation
{
// A recovery helper is optional infrastructure. Discover it when ticked, not
// while constructing the whole navigation tree, and fail into local recovery.
class OptionalPeerAction : public BT::StatefulActionNode
{
  using Action = nav2_msgs::action::NavigateToPose;
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;
  struct Request
  {
    Handle::SharedPtr handle;
    bool answered = false, done = false, success = false, abandoned = false;
  };

public:
  OptionalPeerAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("server_name"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("connect_timeout_s", 2.0, "Wall-clock discovery and acceptance budget"),
      BT::InputPort<double>("result_timeout_s", 120.0, "Wall-clock helper completion budget")};
  }

  BT::NodeStatus onStart() override
  {
    server_ = getInput<std::string>("server_name").value();
    if (!client_) {client_ = rclcpp_action::create_client<Action>(node_, server_, group_);}
    request_ = std::make_shared<Request>();
    started_ = Clock::now();
    sent_ = false;
    return onRunning();
  }

  BT::NodeStatus onRunning() override
  {
    executor_.spin_some();
    const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
    if (request_->done) {
      return request_->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if ((!request_->answered && elapsed >= getInput<double>("connect_timeout_s").value()) ||
      elapsed >= getInput<double>("result_timeout_s").value())
    {
      RCLCPP_WARN(node_->get_logger(), "PEER_RECOVERY_UNAVAILABLE: %s; continuing local recovery",
        server_.c_str());
      abandon();
      return BT::NodeStatus::FAILURE;
    }
    if (!sent_ && client_->action_server_is_ready()) {
      Action::Goal goal;
      goal.pose = getInput<geometry_msgs::msg::PoseStamped>("goal").value();
      Client::SendGoalOptions options;
      const auto request = request_;
      const std::weak_ptr<Client> client = client_;
      options.goal_response_callback = [request, client](Handle::SharedPtr handle) {
          request->answered = true;
          request->handle = handle;
          if (!handle) {request->done = true;}
          else if (request->abandoned) {
            if (auto live = client.lock()) {live->async_cancel_goal(handle);}
          }
        };
      options.result_callback = [request](const Handle::WrappedResult & result) {
          request->done = true;
          request->success = result.code == rclcpp_action::ResultCode::SUCCEEDED;
        };
      client_->async_send_goal(goal, options);
      sent_ = true;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {abandon();}

private:
  void abandon()
  {
    if (!request_) {return;}
    request_->abandoned = true;
    if (request_->handle && !request_->done) {client_->async_cancel_goal(request_->handle);}
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  Client::SharedPtr client_;
  std::shared_ptr<Request> request_;
  Clock::time_point started_;
  std::string server_;
  bool sent_ = false;
};
}  // namespace edgeai_navigation
