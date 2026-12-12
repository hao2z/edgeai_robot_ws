#include <fstream>
#include <iterator>
#include "recovery_history.hpp"
#include <chrono>
#include <thread>
#include <atomic>
#include <gtest/gtest.h>
#include "behaviortree_cpp/bt_factory.h"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/buffer.h"
#include "std_msgs/msg/string.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class NavigationBT : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0,nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    node=rclcpp::Node::make_shared("navigation_bt_test");
    tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
    bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
    geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="odom";goal.pose.position.x=3.;goal.pose.orientation.w=1.;bb->set("goal",goal);
    factory.registerFromPlugin(TEST_PLUGIN_PATH);
    map_pub=node->create_publisher<nav2_msgs::msg::Costmap>("recovery_costmap/costmap_raw",1);
    foot_pub=node->create_publisher<geometry_msgs::msg::PolygonStamped>("recovery_costmap/published_footprint",1);
  }
  void TearDown() override
  {if(server_thread.joinable()){server_executor.cancel();server_thread.join();}}
  void pathValidationService()
  {
    bb->set("server_timeout",std::chrono::milliseconds(200));
    bb->set("wait_for_service_timeout",std::chrono::milliseconds(1000));
    bb->set("bt_loop_duration",std::chrono::milliseconds(10));
    server=rclcpp::Node::make_shared("path_validation_test_server");
    validity=server->create_service<nav2_msgs::srv::IsPathValid>("is_path_valid",
      [this](const nav2_msgs::srv::IsPathValid::Request::SharedPtr,nav2_msgs::srv::IsPathValid::Response::SharedPtr response){response->is_valid=path_valid.load();});
    server_executor.add_node(server);server_thread=std::thread([this]{server_executor.spin();});
    factory.registerFromPlugin(std::string(TEST_NAV2_BT_DIR)+"/libnav2_globally_updated_goal_condition_bt_node.so");
    factory.registerFromPlugin(std::string(TEST_NAV2_BT_DIR)+"/libnav2_path_expiring_timer_condition.so");
    factory.registerFromPlugin(std::string(TEST_NAV2_BT_DIR)+"/libnav2_is_path_valid_condition_bt_node.so");
    factory.registerSimpleAction("ComputeTestPath",[this](BT::TreeNode &){
      ++plan_calls;nav_msgs::msg::Path path;path.header.frame_id="odom";path.header.stamp=node->now();
      geometry_msgs::msg::PoseStamped start;start.header=path.header;start.pose.position.x=2.;start.pose.position.y=2.;start.pose.orientation.w=1.;
      path.poses={start,bb->get<geometry_msgs::msg::PoseStamped>("goal")};bb->set("path",path);path_valid=true;
      return BT::NodeStatus::SUCCESS;
    });
    bb->set("path",nav_msgs::msg::Path{});
  }
  BT::Tree stableBranch(double expiry=10.)
  {
    return factory.createTreeFromText("<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\"><Fallback><ReactiveSequence>"
      "<Inverter><PathExpiringTimer seconds=\""+std::to_string(expiry)+"\" path=\"{path}\"/></Inverter>"
      "<Inverter><GlobalUpdatedGoal/></Inverter><PathNearRobot path=\"{path}\" max_distance=\"0.25\"/>"
      "<IsPathValid path=\"{path}\" server_timeout=\"200\"/></ReactiveSequence><ComputeTestPath/></Fallback></BehaviorTree></root>",bb);
  }
  void publish(bool stale=false,bool occupied=false)
  {
    const auto now=node->now();const builtin_interfaces::msg::Time stamp=now-rclcpp::Duration::from_seconds(stale?2.:0.);
    geometry_msgs::msg::TransformStamped t;t.header.frame_id="odom";t.child_frame_id="base_footprint";
    t.header.stamp=stamp;t.transform.translation.x=robot_x;t.transform.translation.y=2.;t.transform.rotation.w=1.;tf->setTransform(t,"test",false);
    nav2_msgs::msg::Costmap map;map.header.frame_id="odom";map.header.stamp=stamp;
    map.metadata.resolution=.05;map.metadata.size_x=map.metadata.size_y=100;map.metadata.origin.orientation.w=1.;map.data.assign(10000,0);
    // A rear wall blocks both backup candidates but leaves a forward exit.
    for(unsigned y=0;y<100;++y){map.data[y*100+32]=254;}
    // Native Nav2 rasterizes the footprint boundary, so occupy the front edge.
    if(occupied){map.data[40*100+42]=254;}
    map_pub->publish(map);
    geometry_msgs::msg::PolygonStamped foot;foot.header=map.header;
    for(const auto & xy:std::vector<std::pair<double,double>>{{.1225,.175},{-.3225,.175},{-.3225,-.175},{.1225,-.175}}){
      geometry_msgs::msg::Point32 p;p.x=robot_x+xy.first;p.y=2.+xy.second;foot.polygon.points.push_back(p);
    }
    foot_pub->publish(foot);
  }
  BT::NodeStatus run(BT::Tree & tree,bool stale=false,bool occupied=false)
  {
    BT::NodeStatus state=BT::NodeStatus::RUNNING;
    for(int i=0;i<100 && state==BT::NodeStatus::RUNNING;++i){
      publish(stale,occupied);rclcpp::spin_some(node);state=tree.tickOnce();std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return state;
  }
  BT::Tree selector()
  {return factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);}
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  BT::Blackboard::Ptr bb;
  BT::BehaviorTreeFactory factory;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr map_pub;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr foot_pub;
  rclcpp::Node::SharedPtr server;
  rclcpp::Service<nav2_msgs::srv::IsPathValid>::SharedPtr validity;
  rclcpp::executors::SingleThreadedExecutor server_executor;
  std::thread server_thread;
  std::atomic<bool> path_valid{true};
  int plan_calls=0;
  double robot_x=2.;
};

TEST_F(NavigationBT, SelectsForwardWhenBackupSweepBlocked)
{
  auto tree=selector();ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"forward");EXPECT_GT(bb->get<double>("distance"),0.);
}

TEST_F(NavigationBT, TranslationWatchdogUsesRosTimeAndRefreshesOnMeasuredProgress)
{
  auto clock=node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock),RCL_RET_OK);
  auto set_time=[&](double seconds) {
    ASSERT_EQ(rcl_set_ros_time_override(clock,static_cast<int64_t>(seconds*1e9)),RCL_RET_OK);
    publish();
  };
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RecoveryMotionProgress robot_frame="base_footprint" odom_frame="odom" timeout_s="1.5" distance_m="0.005"><Sleep msec="100000"/></RecoveryMotionProgress></BehaviorTree></root>)",bb);
  set_time(100.); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  set_time(101.); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  robot_x+=.006;
  set_time(101.4); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  set_time(102.8); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  set_time(103.); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::FAILURE);
  // A new attempt starts with a fresh progress budget.
  set_time(104.); EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  tree.haltTree();
}

TEST_F(NavigationBT, TranslationWatchdogPreservesSuccessAndDoesNotTreatMissingTfAsImmobility)
{
  auto clock=node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock),RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(clock,100000000000),RCL_RET_OK);
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RecoveryMotionProgress robot_frame="missing_robot" odom_frame="odom" timeout_s="1.5" distance_m="0.005"><Sleep msec="100000"/></RecoveryMotionProgress></BehaviorTree></root>)",bb);
  EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  ASSERT_EQ(rcl_set_ros_time_override(clock,103000000000),RCL_RET_OK);
  EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::RUNNING);
  tree.haltTree();
  auto success=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RecoveryMotionProgress robot_frame="base_footprint" odom_frame="odom" timeout_s="1.5" distance_m="0.005"><AlwaysSuccess/></RecoveryMotionProgress></BehaviorTree></root>)",bb);
  publish(); EXPECT_EQ(success.tickOnce(),BT::NodeStatus::SUCCESS);
}

TEST_F(NavigationBT, GloballyOccupiedStartCanSelectTwentyCentimetresOnClearLocalSweep)
{
  bb->set<uint16_t>("planner_error",205);
  factory.registerSimpleAction("RequireLongMotion",[this](BT::TreeNode &){
    return bb->get<double>("distance") > .10 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RetryUntilSuccessful num_attempts="8"><Sequence><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" planner_error="{planner_error}" kind="{kind}" distance="{distance}" angle="{angle}"/><RequireLongMotion/></Sequence></RetryUntilSuccessful></BehaviorTree></root>)",bb);
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"forward");
  EXPECT_DOUBLE_EQ(bb->get<double>("distance"),.20);
}

TEST_F(NavigationBT, RejectedRecoveryTriesAnotherMotionWithoutWaiting)
{
  std::vector<std::pair<std::string,double>> attempts;
  factory.registerSimpleAction("TestRecovery",[&](BT::TreeNode &){
    attempts.push_back({bb->get<std::string>("kind"),bb->get<double>("distance")});
    return attempts.size()==1 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  });
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RetryUntilSuccessful num_attempts="8"><Sequence><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" kind="{kind}" distance="{distance}" angle="{angle}"/><TestRecovery/></Sequence></RetryUntilSuccessful></BehaviorTree></root>)",bb);
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  ASSERT_EQ(attempts.size(),2u);EXPECT_NE(attempts[0],attempts[1]);
  // Failure at the larger amplitude must leave the shorter same-direction exit available.
  EXPECT_EQ(attempts[0].first,"forward");EXPECT_EQ(attempts[1].first,"forward");
  EXPECT_GT(attempts[0].second,attempts[1].second);
}

TEST_F(NavigationBT, AllRejectedRecoveriesTerminateWithBoundedAttempts)
{
  size_t attempts=0;
  factory.registerSimpleAction("RejectRecovery",[&](BT::TreeNode &){++attempts;return BT::NodeStatus::FAILURE;});
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RetryRecovery num_attempts="30" exhausted="{exhausted}"><Sequence><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" exhausted="{exhausted}" kind="{kind}" distance="{distance}" angle="{angle}"/><RejectRecovery/></Sequence></RetryRecovery></BehaviorTree></root>)",bb);
  ASSERT_EQ(run(tree),BT::NodeStatus::FAILURE);
  EXPECT_EQ(attempts,2u);
}
TEST_F(NavigationBT, StaleDataCannotAuthorizeMotion)
{
  auto tree=selector();EXPECT_EQ(run(tree,true),BT::NodeStatus::FAILURE);
}
TEST_F(NavigationBT, SelfYieldReadsOwnedFleetNamesAndChecksMultiplePeers)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" self_yield_only="true" goal="{goal}" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);
  const std::vector<std::string> peers={
    "unavailable_peer_with_long_namespace", "nearby_peer_with_long_namespace",
    "another_peer_with_long_namespace"};
  node->set_parameter(rclcpp::Parameter("recovery_robot_names",peers));
  for(size_t i=1;i<peers.size();++i){
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id="odom";
    transform.child_frame_id=peers[i]+"/base_footprint";
    transform.header.stamp=node->now();
    transform.transform.translation.x=1.5;
    transform.transform.translation.y=2.+.1*i;
    transform.transform.rotation.w=1.;
    tf->setTransform(transform,"test",false);
  }
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"forward");
  EXPECT_GT(bb->get<double>("distance"),0.);
}
TEST_F(NavigationBT, OccupiedStartCannotAuthorizeMotion)
{
  auto tree=selector();EXPECT_EQ(run(tree,false,true),BT::NodeStatus::FAILURE);
}
TEST_F(NavigationBT, RecoveryProgressUsesMeasuredPoseRatherThanActionSuccess)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" made_progress="{progress}" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(bb->get<bool>("progress"));
  tree.haltTree();robot_x=2.1;
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb->get<bool>("progress"));
}
TEST_F(NavigationBT, NewRppProgressEpochResetsHistory)
{
  auto pub=node->create_publisher<std_msgs::msg::String>("/navigation/rpp_tracking",1);
  auto tree=selector();
  auto feedback=[&](unsigned epoch){
      std_msgs::msg::String msg;msg.data="{\"stamp\":"+std::to_string(node->now().seconds())+
      ",\"goal_frame\":\"odom\",\"goal_x\":3.0,\"goal_y\":0.0,\"progress_epoch\":"+std::to_string(epoch)+"}";
      pub->publish(msg);
    };
  for(int i=0;i<100 && pub->get_subscription_count()==0;++i){std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  ASSERT_GT(pub->get_subscription_count(),0u);feedback(0);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  const auto first_kind=bb->get<std::string>("kind");const auto first_distance=bb->get<double>("distance");
  tree.haltTree();feedback(1);std::this_thread::sleep_for(std::chrono::milliseconds(30));
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),first_kind);EXPECT_EQ(bb->get<double>("distance"),first_distance);
}
TEST_F(NavigationBT, PaddingOnlyOccupancySelectsDedicatedSignedExit)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" actual_footprint="[[0.1125,0.165],[-0.3125,0.165],[-0.3125,-0.165],[0.1125,-0.165]]" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);
  BT::NodeStatus result=BT::NodeStatus::RUNNING;
  for(int i=0;i<100 && result==BT::NodeStatus::RUNNING;++i){
    const auto now=node->now();geometry_msgs::msg::TransformStamped t;
    t.header.frame_id="odom";t.child_frame_id="base_footprint";t.header.stamp=now;
    t.transform.translation.x=2.;t.transform.translation.y=2.;t.transform.rotation.w=1.;tf->setTransform(t,"test",false);
    nav2_msgs::msg::Costmap map;map.header.frame_id="odom";map.header.stamp=now;
    map.metadata.resolution=.005;map.metadata.size_x=map.metadata.size_y=600;map.metadata.origin.orientation.w=1.;map.data.assign(360000,0);
    for(unsigned y=0;y<600;++y){map.data[y*600+423]=254;}
    map_pub->publish(map);
    geometry_msgs::msg::PolygonStamped foot;foot.header=map.header;
    for(const auto & xy:std::vector<std::pair<double,double>>{{.1225,.175},{-.3225,.175},{-.3225,-.175},{.1225,-.175}}){
      geometry_msgs::msg::Point32 p;p.x=2.+xy.first;p.y=2.+xy.second;foot.polygon.points.push_back(p);
    }
    foot_pub->publish(foot);rclcpp::spin_some(node);result=tree.tickOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(result,BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"occupied");EXPECT_LT(bb->get<double>("distance"),0.);
  EXPECT_EQ(bb->get<double>("angle"),0.);
}
TEST_F(NavigationBT, ActualBodyOccupancySelectsDedicatedSignedExit)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" actual_footprint="[[0.1125,0.165],[-0.3125,0.165],[-0.3125,-0.165],[0.1125,-0.165]]" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);
  BT::NodeStatus result=BT::NodeStatus::RUNNING;
  for(int i=0;i<100 && result==BT::NodeStatus::RUNNING;++i){
    const auto now=node->now();geometry_msgs::msg::TransformStamped t;
    t.header.frame_id="odom";t.child_frame_id="base_footprint";t.header.stamp=now;
    t.transform.translation.x=2.;t.transform.translation.y=2.;t.transform.rotation.w=1.;tf->setTransform(t,"test",false);
    nav2_msgs::msg::Costmap map;map.header.frame_id="odom";map.header.stamp=now;
    map.metadata.resolution=.005;map.metadata.size_x=map.metadata.size_y=600;map.metadata.origin.orientation.w=1.;map.data.assign(360000,0);
    for(unsigned y=0;y<600;++y){map.data[y*600+421]=254;}
    map_pub->publish(map);
    geometry_msgs::msg::PolygonStamped foot;foot.header=map.header;
    for(const auto & xy:std::vector<std::pair<double,double>>{{.1225,.175},{-.3225,.175},{-.3225,-.175},{.1225,-.175}}){
      geometry_msgs::msg::Point32 p;p.x=2.+xy.first;p.y=2.+xy.second;foot.polygon.points.push_back(p);
    }
    foot_pub->publish(foot);rclcpp::spin_some(node);result=tree.tickOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(result,BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"occupied");EXPECT_LT(bb->get<double>("distance"),0.);
  EXPECT_EQ(bb->get<double>("angle"),0.);
}
TEST_F(NavigationBT, InvalidationForcesEmptyTypedPath)
{
  nav_msgs::msg::Path path;path.poses.resize(2);bb->set("path",path);
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><InvalidatePath path="{path}"/></BehaviorTree></root>)",bb);
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_TRUE(bb->get<nav_msgs::msg::Path>("path").poses.empty());
}
TEST_F(NavigationBT, ReusesValidPathButReplansOnObstacleGoalChangeAndInvalidation)
{
  pathValidationService();publish();auto tree=stableBranch();
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,1);
  for(int i=0;i<10;++i){publish();ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);}
  EXPECT_EQ(plan_calls,1);
  path_valid=false;ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,2);
  auto goal=bb->get<geometry_msgs::msg::PoseStamped>("goal");goal.pose.position.y=2.5;bb->set("goal",goal);
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,3);
  bb->set("path",nav_msgs::msg::Path{});
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,4);
}
TEST_F(NavigationBT, ExpiringTimerTriggersPeriodicRefresh)
{
  pathValidationService();publish();auto tree=stableBranch(.1);
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,1);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));publish();
  ASSERT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);EXPECT_EQ(plan_calls,2);
}
TEST_F(NavigationBT, PlannerErrorCodeMatchesNativeUint16Port)
{
  bb->set<uint16_t>("code",205);
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><PlannerStartOccupied error_code="{code}"/></BehaviorTree></root>)",bb);
  EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::SUCCESS);bb->set<uint16_t>("code",208);
  EXPECT_EQ(tree.tickOnce(),BT::NodeStatus::FAILURE);
}

TEST_F(NavigationBT, MissingOptionalPeerServiceDoesNotPreventTreeLoadingOrLocalRecovery)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><Fallback>
    <OptionalPeerAction server_name="/missing_robot/navigation/check_peer_blockage" goal="{goal}" connect_timeout_s="0.05"/>
    <AlwaysSuccess/>
  </Fallback></BehaviorTree></root>)",bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
}

TEST_F(NavigationBT, OptionalPeerActionCanRecoverWhenServiceReturns)
{
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main">
    <OptionalPeerAction server_name="/test_peer_check" goal="{goal}" connect_timeout_s="0.05"/>
  </BehaviorTree></root>)",bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::FAILURE);
  using Action=nav2_msgs::action::NavigateToPose;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  server=rclcpp::Node::make_shared("optional_peer_test_server");
  auto action=rclcpp_action::create_server<Action>(server,"/test_peer_check",
    [](const rclcpp_action::GoalUUID &,std::shared_ptr<const Action::Goal>){
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
    [](std::shared_ptr<Handle>){return rclcpp_action::CancelResponse::ACCEPT;},
    [](std::shared_ptr<Handle> handle){handle->succeed(std::make_shared<Action::Result>());});
  server_executor.add_node(server);server_thread=std::thread([this]{server_executor.spin();});
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  tree.haltTree();
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
}

TEST_F(NavigationBT, BusyOptionalPeerFallsBackWithoutRetryingWholeNavigation)
{
  using Action=nav2_msgs::action::NavigateToPose;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  server=rclcpp::Node::make_shared("busy_peer_test_server");
  auto action=rclcpp_action::create_server<Action>(server,"/busy_peer_check",
    [](const rclcpp_action::GoalUUID &,std::shared_ptr<const Action::Goal>){
      return rclcpp_action::GoalResponse::REJECT;},
    [](std::shared_ptr<Handle>){return rclcpp_action::CancelResponse::ACCEPT;},
    [](std::shared_ptr<Handle>){});
  server_executor.add_node(server);server_thread=std::thread([this]{server_executor.spin();});
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><Fallback>
    <OptionalPeerAction server_name="/busy_peer_check" goal="{goal}"/>
    <AlwaysSuccess/>
  </Fallback></BehaviorTree></root>)",bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
}

// Exercise the actual shared XML check, including repeated motion after a 205.
TEST_F(NavigationBT, RecoveryUsesPlannerStartResultInsteadOfMotionSuccess)
{
  std::ifstream source(TEST_RECOVERY_TREE);
  const std::string xml((std::istreambuf_iterator<char>(source)), {});
  const auto begin = xml.find("<BehaviorTree ID=\"RecoveryStartCheck\">");
  ASSERT_NE(begin, std::string::npos);
  const auto end = xml.find("</BehaviorTree>", begin);
  ASSERT_NE(end, std::string::npos);
  uint16_t result = 205;
  int remaining_occupied = 0, motions = 0, probes = 0;
  factory.registerSimpleAction("ComputePathToPose", [&](BT::TreeNode & action) {
    ++probes;
    const uint16_t code = remaining_occupied-- > 0 ? 205 : result;
    action.setOutput("error_code_id", code);
    return code == 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }, {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
    BT::InputPort<std::string>("planner_id"), BT::OutputPort<nav_msgs::msg::Path>("path"),
    BT::OutputPort<uint16_t>("error_code_id")});
  factory.registerSimpleAction("MoveRecovery", [&](BT::TreeNode &) {
    ++motions; return BT::NodeStatus::SUCCESS;
  });
  factory.registerBehaviorTreeFromText("<root BTCPP_format=\"4\">" +
    xml.substr(begin, end + std::string("</BehaviorTree>").size() - begin) + "</root>");
  bb->set("selected_planner", std::string("GridBasedFrontier"));
  const std::string caller = R"(<root BTCPP_format="4"><BehaviorTree ID="Main">
    <RetryUntilSuccessful num_attempts="3"><Sequence><MoveRecovery/>
      <SubTree ID="RecoveryStartCheck" _autoremap="true"/>
    </Sequence></RetryUntilSuccessful></BehaviorTree></root>)";
  // Successful movements cannot hide a persistent occupied start.
  auto tree = factory.createTreeFromText(caller, bb);
  EXPECT_EQ(run(tree), BT::NodeStatus::FAILURE);
  EXPECT_EQ(motions, 3); EXPECT_EQ(probes, 3);
  // Continue recovering until the global planner actually accepts the start.
  motions = probes = 0; result = 0; remaining_occupied = 2;
  tree = factory.createTreeFromText(caller, bb);
  EXPECT_EQ(run(tree), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(motions, 3); EXPECT_EQ(probes, 3);
  // An unreachable goal is handed back to navigation, not treated as occupancy.
  motions = probes = 0; result = 208; remaining_occupied = 0;
  tree = factory.createTreeFromText(caller, bb);
  EXPECT_EQ(run(tree), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(motions, 1); EXPECT_EQ(probes, 1);
}

TEST_F(NavigationBT, OccupiedRecoveryCanContinueAfterMeasuredProgressWithoutForgettingOldPose)
{
  edgeai_navigation::RecoveryHistory history;
  const edgeai_navigation::RecoveryPose start{1., 2., 0.};
  const edgeai_navigation::RecoveryMotion motion{"forward", .05};
  history.add(start, motion);
  EXPECT_TRUE(history.tried({1.01,2.,0.}, motion, .03));
  EXPECT_FALSE(history.tried({1.05,2.,0.}, motion, .03));
  EXPECT_TRUE(history.tried(start, motion, .03));
}

TEST_F(NavigationBT, RecoveryProgressRefreshesBudgetButNoProgressTerminates)
{
  int calls = 0;
  bool progress = true;
  factory.registerSimpleAction("AttemptRecovery", [&](BT::TreeNode &) {
    bb->set("progress", progress); bb->set("exhausted", false);
    return ++calls == 5 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  const std::string xml = R"(<root BTCPP_format="4"><BehaviorTree ID="Main">
    <RetryRecovery num_attempts="2" exhausted="{exhausted}" made_progress="{progress}">
      <AttemptRecovery/>
    </RetryRecovery></BehaviorTree></root>)";
  auto tree = factory.createTreeFromText(xml,bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS); EXPECT_EQ(calls,5);
  calls=0; progress=false;tree=factory.createTreeFromText(xml,bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::FAILURE); EXPECT_EQ(calls,2);
}

TEST_F(NavigationBT, AdaptiveSelectionContinuesPartialUsefulMotion)
{
  auto tree=selector();
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"forward");
  robot_x+=.01;  // Below history position reset, but real non-worsening progress.
  tree.haltTree();
  ASSERT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bb->get<std::string>("kind"),"forward");
  EXPECT_DOUBLE_EQ(bb->get<double>("distance"),.1);
}

TEST_F(NavigationBT, UncheckedSelectionRemainsAvailableAfterCheckedCandidatesExhausted)
{
  auto checked=selector();
  for(int i=0;i<12;++i){run(checked);checked.haltTree();}
  auto unchecked=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><SelectRecovery unchecked="true" max_distance="0.20" max_angle="0.60" distances="0.05;0.10" angles="0.20;0.35" occupied_distances="0.02;0.035;0.05;0.075;0.10;0.15;0.20" occupied_angles="0.10;0.20;0.35;0.50;0.60" goal="{goal}" kind="{kind}" distance="{distance}" angle="{angle}"/></BehaviorTree></root>)",bb);
  ASSERT_EQ(run(unchecked),BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb->get<std::string>("kind")=="unchecked" || bb->get<std::string>("kind")=="unchecked_spin");
}

TEST_F(NavigationBT, RecoveryHardCapSurvivesProgressBudgetReset)
{
  int count=0;
  factory.registerSimpleAction("MovingButStillOccupied",[&](BT::TreeNode &){
    ++count;bb->set("made_progress",true);return BT::NodeStatus::FAILURE;
  });
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><RetryRecovery num_attempts="2" max_total_attempts="5" made_progress="{made_progress}"><MovingButStillOccupied/></RetryRecovery></BehaviorTree></root>)",bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::FAILURE);
  EXPECT_EQ(count,5);
}

TEST_F(NavigationBT, SuccessfulYieldRetriesActualNavigationUntilItSucceeds)
{
  int yields=0,navigations=0;
  factory.registerSimpleAction("TestYield",[&](BT::TreeNode &){++yields;return BT::NodeStatus::SUCCESS;});
  factory.registerSimpleAction("TestNavigation",[&](BT::TreeNode &){
    return ++navigations==3?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  });
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Main">
    <NavigateAfterYield><TestYield/><TestNavigation/></NavigateAfterYield>
    </BehaviorTree></root>)",bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(yields,3);EXPECT_EQ(navigations,3);
}

TEST_F(NavigationBT, FailedYieldReleasesLocalRecoveryAndHaltResetsLoop)
{
  int yields=0,navigations=0,fallbacks=0;
  factory.registerSimpleAction("TestYield",[&](BT::TreeNode &){
    return ++yields==1?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("TestNavigation",[&](BT::TreeNode &){++navigations;return BT::NodeStatus::FAILURE;});
  factory.registerSimpleAction("TestFallback",[&](BT::TreeNode &){++fallbacks;return BT::NodeStatus::SUCCESS;});
  const auto xml=R"(<root BTCPP_format="4"><BehaviorTree ID="Main"><Fallback>
    <NavigateAfterYield><TestYield/><TestNavigation/></NavigateAfterYield><TestFallback/>
    </Fallback></BehaviorTree></root>)";
  auto tree=factory.createTreeFromText(xml,bb);
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(yields,2);EXPECT_EQ(navigations,1);EXPECT_EQ(fallbacks,1);
  yields=0;navigations=0;
  tree=factory.createTreeFromText(xml,bb);
  EXPECT_EQ(tree.tickExactlyOnce(),BT::NodeStatus::RUNNING);
  tree.haltTree();
  EXPECT_EQ(run(tree),BT::NodeStatus::SUCCESS);
  EXPECT_EQ(navigations,0);  // Halt returns to yielding, whose next request fails.
}
