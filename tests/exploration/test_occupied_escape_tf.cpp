#include <gtest/gtest.h>
#include <thread>
#include "occupied_escape.cpp"

using nav2_behaviors::Status;
using Action = nav2_msgs::action::DriveOnHeading;

class EscapeTF : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("escape_tf_test", options);
    node->declare_parameter("cycle_frequency", 10.0);
    node->declare_parameter("local_frame", "odom");
    node->declare_parameter("global_frame", "map");
    node->declare_parameter("robot_base_frame", "base_footprint");
    node->declare_parameter("transform_tolerance", .1);
    node->declare_parameter("recovery_unchecked_tf_wait_timeout_s", .03);
    node->declare_parameter("recovery_no_progress_timeout_s", .03);
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    escape.configure(node, "escape_occupied_unchecked", tf, nullptr, nullptr);
    escape.activate();
    goal = std::make_shared<Action::Goal>();
    goal->target.x = -.1; goal->speed = .03;
    goal->time_allowance = rclcpp::Duration::from_seconds(10.);
  }
  void TearDown() override {escape.deactivate(); escape.cleanup();}
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  edgeai_navigation::OccupiedEscape escape;
  std::shared_ptr<Action::Goal> goal;
};

TEST_F(EscapeTF, MissingTransformWaitsThenFailsWithTfError)
{
  ASSERT_EQ(escape.onRun(goal).status, Status::SUCCEEDED);
  EXPECT_EQ(escape.onCycleUpdate().status, Status::RUNNING);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  const auto result = escape.onCycleUpdate();
  EXPECT_EQ(result.status, Status::FAILED);
  EXPECT_EQ(result.error_code, Action::Result::TF_ERROR);
}

TEST_F(EscapeTF, TransformReturningWithinGraceResumesMotion)
{
  ASSERT_EQ(escape.onRun(goal).status, Status::SUCCEEDED);
  EXPECT_EQ(escape.onCycleUpdate().status, Status::RUNNING);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_footprint";
  transform.transform.rotation.w = 1.;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  EXPECT_EQ(escape.onCycleUpdate().status, Status::RUNNING);
  transform.transform.translation.x = -.11;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  EXPECT_EQ(escape.onCycleUpdate().status, Status::SUCCEEDED);
}

TEST_F(EscapeTF, PausedRosClockDoesNotConsumeMotionBudget)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_footprint";
  transform.transform.rotation.w = 1.;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));
  ASSERT_EQ(escape.onRun(goal).status, Status::SUCCEEDED);
  ASSERT_EQ(escape.onCycleUpdate().status, Status::RUNNING);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  EXPECT_EQ(escape.onCycleUpdate().status, Status::RUNNING);
  ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), 100000000), RCL_RET_OK);
  const auto result = escape.onCycleUpdate();
  EXPECT_EQ(result.status, Status::FAILED);
  EXPECT_EQ(result.error_code, Action::Result::TIMEOUT);
}

TEST_F(EscapeTF, UncheckedSpinRequiresSignedProgressAndHandlesYawWrap)
{
  edgeai_navigation::OccupiedSpin spin;
  spin.configure(node, "spin_occupied_unchecked", tf, nullptr, nullptr);
  spin.activate();
  auto command = std::make_shared<nav2_msgs::action::Spin::Goal>();
  command->time_allowance = rclcpp::Duration::from_seconds(6.);
  auto yaw = [&](double angle) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "odom";
      transform.child_frame_id = "base_footprint";
      transform.transform.rotation.z = std::sin(angle / 2.);
      transform.transform.rotation.w = std::cos(angle / 2.);
      EXPECT_TRUE(tf->setTransform(transform, "test", true));
    };
  for (const double sign : {1., -1.}) {
    command->target_yaw = sign * .35;
    yaw(sign * 3.05);
    EXPECT_EQ(spin.onRun(command).status, Status::SUCCEEDED);
    EXPECT_EQ(spin.onCycleUpdate().status, Status::RUNNING);
    yaw(sign * 2.65);  // Wrong-way motion must not count as completion.
    EXPECT_EQ(spin.onCycleUpdate().status, Status::RUNNING);
    yaw(-sign * 2.85);  // Cross +/-pi in the requested direction.
    EXPECT_EQ(spin.onCycleUpdate().status, Status::SUCCEEDED);
  }
  spin.deactivate(); spin.cleanup();
}

TEST_F(EscapeTF, UncheckedSpinRejectsInvalidGoalsAndTimesOutWithoutMotion)
{
  edgeai_navigation::OccupiedSpin spin;
  spin.configure(node, "spin_occupied_unchecked", tf, nullptr, nullptr);
  spin.activate();
  auto command = std::make_shared<nav2_msgs::action::Spin::Goal>();
  command->time_allowance = rclcpp::Duration::from_seconds(6.);
  command->target_yaw = 0.;
  EXPECT_EQ(spin.onRun(command).status, Status::FAILED);
  command->target_yaw = .7;
  EXPECT_EQ(spin.onRun(command).status, Status::FAILED);
  command->target_yaw = .35;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom"; transform.child_frame_id = "base_footprint";
  transform.transform.rotation.w = 1.;
  EXPECT_TRUE(tf->setTransform(transform, "test", true));
  EXPECT_EQ(spin.onRun(command).status, Status::SUCCEEDED);
  EXPECT_EQ(spin.onCycleUpdate().status, Status::RUNNING);
  EXPECT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), 100000000), RCL_RET_OK);
  EXPECT_EQ(spin.onCycleUpdate().error_code, nav2_msgs::action::Spin::Result::TIMEOUT);
  node->set_parameter(rclcpp::Parameter("use_sim_time", false));
  EXPECT_EQ(spin.onRun(command).status, Status::FAILED);
  spin.deactivate(); spin.cleanup();
}
