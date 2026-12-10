// Copyright (c) 2026 EdgeAI project contributors
// Licensed under the Apache License, Version 2.0.

#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/path_handler.hpp"

class PathHandlerBounds : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    map_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("isolated_costmap");
    map_->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    map_->set_parameter(rclcpp::Parameter("robot_base_frame", "map"));
    map_->set_parameter(rclcpp::Parameter("global_frame", "map"));
    map_->configure();
    map_->getCostmap()->resizeMap(100, 100, .05, -2.5, -2.5);
    auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    tf_ = std::make_shared<tf2_ros::Buffer>(clock);
    handler_ = std::make_unique<nav2_regulated_pure_pursuit_controller::PathHandler>(
      tf2::durationFromSec(.1), tf_, map_);
  }

  nav_msgs::msg::Path plan(std::initializer_list<double> xs)
  {
    nav_msgs::msg::Path result;
    result.header.frame_id = "map";
    for (double x : xs) {
      auto pose = robot(x);
      result.poses.push_back(pose);
    }
    return result;
  }

  geometry_msgs::msg::PoseStamped robot(double x = 0.)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.;
    return pose;
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_regulated_pure_pursuit_controller::PathHandler> handler_;
};

TEST_F(PathHandlerBounds, SparseTwoPointPlanKeepsValidBegin)
{
  for (double search : {0., .6, 1., 2.}) {
    handler_->setPlan(plan({0., 1.}));
    auto transformed = handler_->transformGlobalPlan(robot(), search, false);
    ASSERT_EQ(transformed.poses.size(), 2u);
    EXPECT_DOUBLE_EQ(transformed.poses.front().pose.position.x, 0.);
    EXPECT_DOUBLE_EQ(transformed.poses.back().pose.position.x, 1.);
  }
}

TEST_F(PathHandlerBounds, RepeatedPruningCanExposeASparseFirstSegment)
{
  handler_->setPlan(plan({0., .1, .2, 1.2}));
  auto first = handler_->transformGlobalPlan(robot(.2), .6, false);
  ASSERT_EQ(first.poses.size(), 3u);
  EXPECT_DOUBLE_EQ(first.poses.front().pose.position.x, .1);
  auto second = handler_->transformGlobalPlan(robot(.2), .6, false);
  ASSERT_EQ(second.poses.size(), 3u);
  EXPECT_DOUBLE_EQ(second.poses.front().pose.position.x, .1);
}

TEST_F(PathHandlerBounds, ShortSearchOnLongPlanDoesNotUnderflow)
{
  handler_->setPlan(plan({0., 1., 2.}));
  auto transformed = handler_->transformGlobalPlan(robot(), .6, false);
  ASSERT_EQ(transformed.poses.size(), 3u);
  EXPECT_DOUBLE_EQ(transformed.poses.front().pose.position.x, 0.);
}

TEST_F(PathHandlerBounds, EmptyAndSinglePointPoliciesAreUnchanged)
{
  handler_->setPlan(plan({}));
  EXPECT_THROW(handler_->transformGlobalPlan(robot(), .6, false), nav2_core::InvalidPath);
  handler_->setPlan(plan({0.}));
  EXPECT_THROW(handler_->transformGlobalPlan(robot(), .6, true), nav2_core::InvalidPath);
  EXPECT_EQ(handler_->transformGlobalPlan(robot(), .6, false).poses.size(), 1u);
}
