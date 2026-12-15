#include <algorithm>
#include <chrono>
#include <array>
#include <iostream>
#include <sstream>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <optional>
#include <spawn.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "edgeai_interfaces/action/execute_task.hpp"
#include "edgeai_interfaces/action/manage_stage.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nlohmann/json.hpp"

#include "mission_process.hpp"
class Coordinator : public rclcpp::Node
{
public:
  Json c;
  fs::path directory, config;
  bool exploration_done = false, cancel = false;
  double known_area = 0.0;
  bool valid_map = false, mapping_accepted = false;
  int mapping_supplements = 0;
  std::optional<Clock::time_point> exploration_started;
  Clock::time_point map_received{};
  int available_frontiers = -1;
  Clock::time_point frontier_received{};
  std::string reason, phase = "STARTING";
  bool task_retry_blocked = false;
  bool task_stop_confirmed = true;
  std::string requested_stage, selected_stage = "integrated", stage_control_error;
  bool stage_switching = false;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> stage_controls;
  Json stopped_task_result=Json::object();

  bool persistent() const {return c.value("continue_on_task_failure",false);}
  auto retryDelay() const {
    return rclcpp::Duration::from_seconds(c.value("task_retry_delay_s",5.));
  }
  std::optional<Json> missing_targets;
  Json rescue_results=Json::array();
  Json task2b_results=Json::array();
  bool localization_ready = false;
  bool operator_start = false;
  std::string checkpoint_json;
  Json runtime_state = Json::object();
  Clock::time_point runtime_received{};
  Clock::time_point runtime_started = Clock::now();
  bool reference_received = false;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr runtime_subscription;
  Child exploration_task_server, search_task_server, single_task_server, joint_task_server, fleet_rescue_server;
  Json supervised_processes;
  Clock::time_point next_health_check{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr completion;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr frontier_subscription;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr joint_subscription;
  Clock::time_point joint_received{};
  std::string joint_failure;
  bool joint_seen=false, joint_finalized=false;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service;

  Coordinator() : Node("mission_coordinator")
  {
    config = declare_parameter<std::string>("config", "");
    c = readJson(config); directory = c.at("directory").get<std::string>();
    operator_start = declare_parameter<bool>("operator_start",false);
    // A session resumed from an earlier session's map/targets starts from the
    // checkpoint R1 staged for it (stage "rescue", localization not yet ready),
    // without waiting for an operator.
    const bool resumed = c.contains("resumed_from");
    if((operator_start || resumed) && fs::exists(directory/"coordinator-checkpoint.json")) {
      const auto saved=readJson(directory/"coordinator-checkpoint.json");
      if(saved.at("session")!=directory.filename().string()) {
        throw std::runtime_error("Coordinator checkpoint belongs to another session");
      }
      if(saved.contains("missing_targets")) {missing_targets=saved.at("missing_targets");}
      localization_ready=saved.value("localization_ready",false);
      rescue_results=saved.value("rescue_results",Json::array());
      task2b_results=saved.value("task2b_results",Json::array());
      selected_stage=saved.value("stage",std::string("integrated"));
    }
    set_parameter(rclcpp::Parameter("use_sim_time",c.at("use_sim_time").get<bool>()));
    if (c.value("joint_mapping",false)) {
      joint_subscription=create_subscription<std_msgs::msg::String>("/joint_mapping/status",rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          try {
            auto status=Json::parse(message->data);joint_received=Clock::now();joint_seen=true;
            joint_finalized=status.value("finalized",false);
            joint_failure=status.value("failure_reason",std::string());
          } catch (const Json::exception &) {joint_failure="Invalid joint SLAM status";}
        });
    }
    fs::create_directories(directory);
    state = create_publisher<std_msgs::msg::String>("/mission/state", rclcpp::QoS(1).transient_local());
    runtime_subscription=create_subscription<std_msgs::msg::String>("/mission/stages/state",
      rclcpp::QoS(1).transient_local(),[this](std_msgs::msg::String::ConstSharedPtr message) {
        try {
          auto received=Json::parse(message->data);
          if(!received.is_object()) {return;}
          const auto session=c.value("session_id",directory.filename().string());
          if(received.contains("session_id") && received.at("session_id")!=session) {return;}
          runtime_state=std::move(received);runtime_received=Clock::now();
          recordReference();
        }
        catch(const Json::exception &) {runtime_state=Json::object();}
      });
    if(!c.value("joint_mapping",false)) {
      completion = create_subscription<std_msgs::msg::Empty>("/robot1/exploration_complete", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::Empty::ConstSharedPtr) {exploration_done = true;});
    }
    map_subscription = create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
        const double r = m->info.resolution;
        valid_map = std::isfinite(r) && r > 0 && !m->data.empty() &&
          m->data.size() == size_t(m->info.width)*m->info.height;
        if (!valid_map) {return;}
        size_t known = 0;
        for (auto v : m->data) {if (v >= 0 && v <= 100) {++known;}}
        known_area = known*r*r; map_received = Clock::now();
      });
    frontier_subscription = create_subscription<std_msgs::msg::Int32>("/explore/available_frontiers", 1,
      [this](std_msgs::msg::Int32::ConstSharedPtr m) {available_frontiers=m->data;frontier_received=Clock::now();});
    stop_service = create_service<std_srvs::srv::Trigger>("/mission/stop",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        cancel = true; response->success = true; response->message = "Cancellation requested; wait for mission result";
      });
    for (const std::string stage : {"mapping", "target_search", "rescue", "task2b"}) {
      stage_controls.push_back(create_service<std_srvs::srv::Trigger>("/mission/start_stage/"+stage,
        [this, stage](std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::string error;
          if(cancel) {error="Mission is stopping";}
          else if(stage_switching || !requested_stage.empty()) {error="Stage transition already pending";}
          else if(stage=="mapping" && localization_ready) {error="Mapping restart requires a new session after localization";}
          else if(stage!="mapping" && !valid_map) {error="A valid map is required";}
          else if(stage=="rescue" && !missing_targets) {error="Complete target search before starting rescue";}
          else if(stage=="task2b" && !localization_ready) {error="Localization must be ready before Task 2B";}
          else if(stage=="task2b" && !c.value("task2b_interactive",false) && !c.contains("task2b_plan")) {
            error="Task 2B was disabled for this session";
          }
          response->success=error.empty();
          if(error.empty()) {
            requested_stage=stage;
            event("STAGE_REQUESTED",{{"stage",stage}});
            response->message="Accepted; wait for STAGE_STARTED or query /mission/control/status";
          } else {response->message=error;}
        }));
    }
    stage_controls.push_back(create_service<std_srvs::srv::Trigger>("/mission/control/status",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success=true;
        response->message=Json({{"session",directory.filename().string()},
          {"stage",selected_stage},{"pending",requested_stage},{"switching",stage_switching},
          {"error",stage_control_error},{"phase",phase}}).dump();
      }));
    event("STARTING", { {"scheduler", "fixed_rules"}, {"cooperative", c.at("cooperative")} });
  }
  void event(const std::string & name, Json extra = Json::object())
  {
    Json checkpoint{{"session",directory.filename().string()},{"stage",selected_stage},
      {"localization_ready",localization_ready},{"rescue_results",rescue_results},
      {"task2b_results",task2b_results}};
    if(missing_targets) {checkpoint["missing_targets"]=*missing_targets;}
    const auto serialized=checkpoint.dump();
    if(serialized!=checkpoint_json) {
      writeJson(directory/"coordinator-checkpoint.json",checkpoint);
      checkpoint_json=serialized;
    }
    phase = name; extra["phase"] = name; extra["sim_time"] = now().seconds();
    extra["wall_monotonic_s"] = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    std_msgs::msg::String m; m.data = extra.dump(); state->publish(m);
    std::ofstream(directory/"mission-events.jsonl", std::ios::app) << m.data << '\n';
    RCLCPP_INFO(get_logger(), "MISSION_%s: %s", name.c_str(), m.data.c_str());
  }
  void recordReference()
  {
    if(reference_received) {return;}
    const auto reference=runtime_state.value("reference",Json());
    if(!reference.is_object()) {return;}
    for(const auto key:{"mapping_start_pose","arena_in_map"}) {
      if(!reference.contains(key) || !reference.at(key).is_array() || reference.at(key).size()!=3) {return;}
      for(const auto & value:reference.at(key)) {
        if(!value.is_number() || !std::isfinite(value.get<double>())) {return;}
      }
    }
    writeJson(directory/"mission-reference.json",reference);
    reference_received=true;
    event("INITIAL_REFERENCE",{{"primary_start_map",reference.at("mapping_start_pose")},
      {"arena_in_map",reference.at("arena_in_map")}});
  }
  bool runtimeFresh() const
  {
    return runtime_received!=Clock::time_point{} &&
      std::chrono::duration<double>(Clock::now()-runtime_received).count()<=
        c.value("stage_management",Json::object()).value("status_timeout_s",5.);
  }
  void stopNavigation()
  {
    for (const auto & ns : c.at("fleet").at("localization_robots").get<std::vector<std::string>>()) {
      auto client = create_client<std_srvs::srv::Trigger>("/"+ns+"/navigation_authority/stop");
      auto until = Clock::now()+std::chrono::seconds(2);
      while (rclcpp::ok() && !client->service_is_ready() && Clock::now() < until) {
        rclcpp::spin_some(shared_from_this()); std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if (client->service_is_ready()) {
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        while (rclcpp::ok() && future.wait_for(std::chrono::seconds(0)) != std::future_status::ready && Clock::now() < until) {
          rclcpp::spin_some(shared_from_this()); std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
    }
  }
  bool healthy()
  {
    if (Clock::now() < next_health_check) {return true;}
    next_health_check = Clock::now()+std::chrono::milliseconds(250);
    if(c.value("remote_execution",false)) {
      if(runtime_received==Clock::time_point{}) {
        if(std::chrono::duration<double>(Clock::now()-runtime_started).count()>
            c.value("stage_management",Json::object()).value("status_timeout_s",5.)) {
          reason="Stage manager status unavailable";return false;
        }
      } else {
        if(!runtimeFresh()) {reason="Stage manager status expired";return false;}
        const auto health=runtime_state.value("health",Json::object());
        if(!health.is_object() || !health.value("healthy",false)) {
          reason=health.is_object()?health.value("reason",std::string()):std::string();
          if(reason.empty()) {reason="Stage manager health unavailable or unhealthy";}
          return false;
        }
      }
    }
    if (localization_ready) {
      // A restarted coordinator must receive the surviving stage owner's first
      // snapshot before evaluating its restored localization checkpoint.
      if(runtime_received==Clock::time_point{} && Clock::now()-runtime_started<
          std::chrono::duration<double>(c.value("stage_management",Json::object()).value("status_timeout_s",5.))) {
        return true;
      }
      if(!runtimeFresh()) {
        reason="Stage manager status expired";return false;
      }
      if(!runtime_state.value("localization",Json::object()).value("ready",false)) {
        reason="Mission localization runtime exited or lost readiness";return false;
      }
    }
    if(c.value("joint_mapping",false)) {
      if(exploration_task_server.done()) {reason="Exploration task server exited";return false;}
      if(!joint_failure.empty()) {reason="Joint SLAM failure: "+joint_failure;return false;}
      // Stopping/restarting mapping profiles intentionally interrupts graph updates.
      // Only enforce this watchdog while the stage owner reports mapping ready.
      if(runtime_state.value("mapping_ready",false) && joint_seen && !joint_finalized &&
         Clock::now()-joint_received>std::chrono::seconds(5)) {
        reason="Joint SLAM status stopped updating";return false;
      }
    }
    if(c.at("rescue_enabled").get<bool>() && search_task_server.done()) {reason="Target search task server exited";return false;}
    if(c.at("rescue_enabled").get<bool>() && c.value("fleet_rescue",false) && fleet_rescue_server.done()) {reason="Fleet rescue task server exited";return false;}
    if(c.at("rescue_enabled").get<bool>() && single_task_server.done()) {reason="Single-target rescue task server exited";return false;}
    if(c.at("rescue_enabled").get<bool>() && c.at("cooperative").get<bool>() && joint_task_server.done()) {reason="Cooperative-target rescue task server exited";return false;}
    // Remote stage owners report their own process identities through ROS.
    if(c.value("remote_execution",false)) {return true;}
    auto path = directory/"mission-processes.json";
    if (supervised_processes.is_null()) {
      if (!fs::exists(path)) {return true;}
      supervised_processes = readJson(path);  // Atomic, immutable launch identities; not read on every tick.
    }
    for (const auto & item : supervised_processes.items()) {
      if (item.key() == "explorer" && exploration_done && !c.value("joint_mapping",false)) {continue;}
      auto proc = fs::path("/proc")/std::to_string(item.value().at("pid").get<int>())/"stat";
      std::ifstream f(proc); std::string line;
      if (!std::getline(f, line)) {reason = "Required process exited: " + item.key(); return false;}
      // Fields after the final ')' start at stat field 3 (comm may contain spaces).
      std::istringstream fields(line.substr(line.rfind(')')+2)); std::string value;
      for (int i = 3; i <= 22; ++i) {
        fields >> value;
        if (i == 3 && value == "Z") {reason = "Required process exited: " + item.key(); return false;}
      }
      if (value != item.value().at("start_ticks").get<std::string>()) {
        reason = "Required process identity changed: " + item.key(); return false;
      }
    }
    return true;
  }
  void stopOwnedProcess(const fs::path & path,const std::string & event_name)
  {
    if(c.value("remote_execution",false)) {return;}
    if (!fs::exists(path)) {return;}
    const auto record = readJson(path); const auto pid = record.at("pid").get<int>();
    std::ifstream f(fs::path("/proc")/std::to_string(pid)/"stat"); std::string line;
    if (!std::getline(f, line) || getpgid(pid) != pid) {return;}
    std::istringstream fields(line.substr(line.rfind(')')+2)); std::string tick;
    for (int i = 3; i <= 22; ++i) {fields >> tick;}
    if (tick != record.at("start_ticks").get<std::string>()) {return;}
    event(event_name, {{"pid", pid}});
    kill(-pid, SIGTERM);
    const auto end = Clock::now()+std::chrono::seconds(5);
    while (kill(pid, 0) == 0 && Clock::now() < end) {std::this_thread::sleep_for(std::chrono::milliseconds(20));}
    if (kill(pid, 0) == 0) {kill(-pid, SIGKILL);}
  }
};

// Startup readiness only. Joint navigation and completion live in ExecuteTask.
class AwaitMappingReady : public BT::StatefulActionNode
{
  Coordinator & n;
  Clock::time_point launched;
public:
  AwaitMappingReady(const std::string & name,const BT::NodeConfig & config,Coordinator & node)
  : StatefulActionNode(name,config),n(node) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override
  {launched=Clock::now();n.event("WAITING_MAPPING_READY");return onRunning();}
  BT::NodeStatus onRunning() override
  {
    if(n.runtimeFresh() && n.runtime_state.value("mapping_ready",false)) {
      n.event("MAPPING_READY");return BT::NodeStatus::SUCCESS;
    }
    if(Clock::now()-launched>std::chrono::seconds(90)) {
      n.reason="Startup readiness timeout";return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}
};

#include "stage_action.hpp"

// Task switching belongs to the coordinator tree, never the velocity/authority layer.
class AwaitFrontier : public BT::StatefulActionNode
{
  Coordinator & n;
  Clock::time_point started, last_valid;
public:
  AwaitFrontier(const std::string & name,const BT::NodeConfig & config,Coordinator & node)
  : StatefulActionNode(name,config),n(node) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {started=last_valid=Clock::now();return onRunning();}
  BT::NodeStatus onRunning() override
  {
    const bool fresh=n.frontier_received>=started && Clock::now()-n.frontier_received<std::chrono::milliseconds(1500);
    if (fresh && n.available_frontiers>=0) {last_valid=Clock::now();}
    if (fresh && n.available_frontiers>0) {
      n.event("MAPPING_FRONTIER_AVAILABLE",{{"available_frontiers",n.available_frontiers}});
      return BT::NodeStatus::SUCCESS;
    }
    if (Clock::now()-last_valid>std::chrono::seconds(5)) {
      n.reason="Frontier monitoring unavailable during mapping supplement";return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}
};

class ExecuteTask : public BT::StatefulActionNode
{
  using Action=edgeai_interfaces::action::ExecuteTask;
  using Handle=rclcpp_action::ClientGoalHandle<Action>;
  Coordinator & n;
  rclcpp_action::Client<Action>::SharedPtr client;
  std::shared_future<Handle::SharedPtr> sent;
  std::shared_future<Handle::WrappedResult> result;
  Handle::SharedPtr handle;
  Clock::time_point started;
  std::string task;
  std::string stage, request_id;
  std::vector<int32_t> target_ids;
public:
  ExecuteTask(const std::string & name,const BT::NodeConfig & config,Coordinator & node):StatefulActionNode(name,config),n(node) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("task"),BT::InputPort<std::vector<int32_t>>("target_ids"),
      BT::InputPort<std::string>("stage", "2A", "Rescue stage"), BT::InputPort<std::string>("request_id"),
      BT::InputPort<bool>("allow_partial",false,"Proceed after a clean partial rescue"),
      BT::InputPort<Json>("task_options"),
      BT::OutputPort<Json>("outcome")};
  }
  BT::NodeStatus onStart() override
  {
    task=getInput<std::string>("task").value();started=Clock::now();sent={};result={};handle.reset();
    n.task_stop_confirmed=true;
    n.stopped_task_result=Json::object();
    stage=getInput<std::string>("stage").value();
    const auto request=getInput<std::string>("request_id");
    request_id=request?request.value():"";
    if(task!="explore" && task!="find_targets" && task!="single_rescue" && task!="cooperative_rescue" && task!="fleet_rescue") {throw std::runtime_error("Unregistered task");}
    target_ids.clear();
    if(task=="single_rescue" || task=="cooperative_rescue" || task=="fleet_rescue") {
      target_ids=getInput<std::vector<int32_t>>("target_ids").value();
      if(n.persistent() && stage=="2A") {
        for (const auto & attempt:n.rescue_results) {
          if(attempt.at("task")==task && attempt.at("stage")=="2A") {
            for(const auto & id:attempt.at("completed_target_ids")) {
              target_ids.erase(std::remove(target_ids.begin(),target_ids.end(),id.get<int32_t>()),target_ids.end());
            }
          }
        }
        if(target_ids.empty()) {return BT::NodeStatus::SUCCESS;}
      }
    }
    if(task=="explore") {
      n.exploration_done=false;
      if(!n.exploration_started) {n.exploration_started=started;}
      n.event("EXPLORING",{{"source","exploration_task"}});
    }
    client=rclcpp_action::create_client<Action>(&n,"/mission/tasks/"+task+"/execute");
    Json details{{"task",task}};
    if(!target_ids.empty()) {details["target_ids"]=target_ids;details["stage"]=stage;}
    n.event("TASK_REQUESTED",details);return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if(!sent.valid()) {
      if(!client->action_server_is_ready()) {
        if(Clock::now()-started>std::chrono::seconds(15)) {n.reason="Task server unavailable: "+task;return BT::NodeStatus::FAILURE;}
        return BT::NodeStatus::RUNNING;
      }
      Action::Goal goal;goal.task_id=n.directory.filename().string()+":"+task;
      if(!request_id.empty()) {goal.task_id+=":"+request_id;}
      goal.target_ids=target_ids;
      const auto options_input=getInput<Json>("task_options");
      if(options_input) {goal.options_json=options_input.value().dump();}
      for(const auto id:target_ids) {goal.task_id+=":"+std::to_string(id);}
      auto options=rclcpp_action::Client<Action>::SendGoalOptions();
      options.feedback_callback=[this](auto,std::shared_ptr<const Action::Feedback> feedback) {
        n.event("TASK_FEEDBACK",{{"task",task},{"unit",feedback->phase},
          {"details",feedback->details_json.empty()?Json::object():Json::parse(feedback->details_json)}});
      };
      sent=client->async_send_goal(goal,options);return BT::NodeStatus::RUNNING;
    }
    if(!handle) {
      if(sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {return BT::NodeStatus::RUNNING;}
      handle=sent.get();if(!handle) {n.reason="Task rejected: "+task;return BT::NodeStatus::FAILURE;}
      result=client->async_get_result(handle);
    }
    if(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {return BT::NodeStatus::RUNNING;}
    const auto terminal=result.get();bool okay=terminal.code==rclcpp_action::ResultCode::SUCCEEDED && terminal.result->success;
    Json details{{"task",task},{"success",okay},{"reason",terminal.result->reason}};
    const auto data=terminal.result->result_json.empty()?Json::object():Json::parse(terminal.result->result_json);
    const bool clean_failure=terminal.code==rclcpp_action::ResultCode::ABORTED &&
      data.value("safe_to_continue",false);
    if(n.persistent() && !okay && !clean_failure) {n.task_retry_blocked=true;}
    if(!target_ids.empty()) {
      details["task_id"]=terminal.result->task_id;
      details["stage"]=stage;
      details["target_ids"]=target_ids;
      details["completed_target_ids"]=terminal.result->completed_target_ids;
      if(data.contains("instruction_revision")) {details["instruction_revision"]=data.at("instruction_revision");}
      if(task=="fleet_rescue" && n.missing_targets) {
        const auto & rescued=terminal.result->completed_target_ids;
        auto & missing=*n.missing_targets;
        missing.erase(std::remove_if(missing.begin(),missing.end(),[&](const Json & target) {
          return std::find(rescued.begin(),rescued.end(),target.at("id").get<int32_t>())!=rescued.end();
        }),missing.end());
      }
      details["status"]=static_cast<int>(terminal.code);
      details["stage_completed"]=data.value("stage_completed",false);
      details["safe_to_continue"]=terminal.code==rclcpp_action::ResultCode::ABORTED &&
        (clean_failure || (!n.persistent() && details.at("stage_completed").get<bool>()));
      n.rescue_results.push_back(details);
      if(data.contains("task_result")) {n.rescue_results.back()["task_result"]=data.at("task_result");}
      if(stage=="2B") {setOutput("outcome",details);}
      // Task 2A may proceed to cooperative rescue after a clean partial
      // single-robot stage. The Action and mission report retain the failure.
      if(!okay && getInput<bool>("allow_partial").value() && terminal.code==rclcpp_action::ResultCode::ABORTED &&
         (!n.persistent() || clean_failure) && n.c.value("post_mapping_localization",false) &&
         n.c.value("cooperative",false)) {
        okay=data.value("stage_completed",false);
      }
    }
    if(task=="find_targets" && (okay || (clean_failure && getInput<bool>("allow_partial").value()))) {
      const auto result=Json::parse(terminal.result->result_json);
      n.missing_targets=result.at("task_result").at("missing");
      if(!n.missing_targets->is_array()) {throw std::runtime_error("Invalid target search result");}
      details["missing_targets"]=*n.missing_targets;
      details["partial"]=!okay;
      okay=true;
    }
    n.event("TASK_FINISHED",details);
    if(task=="explore" && okay) {n.exploration_done=true;n.event("FRONTIERS_EXHAUSTED",{{"source","exploration_task"}});}
    if(!okay) {n.reason=task+": "+terminal.result->reason;}
    return okay?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  }
  void onHalted() override
  {
    const auto end=Clock::now()+std::chrono::seconds(20);
    if(!handle && sent.valid()) {
      while(sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<end) {rclcpp::spin_some(n.shared_from_this());std::this_thread::sleep_for(std::chrono::milliseconds(20));}
      if(sent.wait_for(std::chrono::seconds(0))==std::future_status::ready) {handle=sent.get();if(handle) {result=client->async_get_result(handle);}}
    }
    if(handle && result.valid() && result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      client->async_cancel_goal(handle);
      while(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<end) {rclcpp::spin_some(n.shared_from_this());std::this_thread::sleep_for(std::chrono::milliseconds(20));}
      if(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        n.task_stop_confirmed=false;n.event("TASK_STOP_UNCONFIRMED",{{"task",task}});
      }
    }
    if(!handle && sent.valid() && sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      n.task_stop_confirmed=false;
    }
    if(result.valid() && result.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      const auto terminal=result.get();
      const auto data=terminal.result->result_json.empty()?Json::object():Json::parse(terminal.result->result_json);
      n.task_stop_confirmed=terminal.code==rclcpp_action::ResultCode::SUCCEEDED || data.value("safe_to_continue",false);
      n.stopped_task_result={{"completed_target_ids",terminal.result->completed_target_ids}};
    }
  }
};

class RetryMissionStage : public BT::DecoratorNode
{
  Coordinator & n;
  rclcpp::Time retry_at{0,0,RCL_ROS_TIME};
public:
  RetryMissionStage(const std::string & name,const BT::NodeConfig & config,Coordinator & node)
  : DecoratorNode(name,config),n(node) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("stage")};}

  BT::NodeStatus tick() override
  {
    if(n.now()<retry_at) {return BT::NodeStatus::RUNNING;}
    setStatus(BT::NodeStatus::RUNNING);
    const auto status=child_node_->executeTick();
    if(status!=BT::NodeStatus::FAILURE || !n.persistent() || n.task_retry_blocked) {return status;}
    resetChild();
    const auto stage=getInput<std::string>("stage").value();
    if(stage=="mapping") {n.mapping_supplements=0;}
    retry_at=n.now()+n.retryDelay();
    n.event("STAGE_RETRY",{{"step",stage},{"reason",n.reason},
      {"delay_s",n.retryDelay().seconds()}});
    return BT::NodeStatus::RUNNING;
  }

  void halt() override {retry_at=rclcpp::Time(0,0,RCL_ROS_TIME);DecoratorNode::halt();}
};

class ForEachCooperativeTarget : public BT::DecoratorNode
{
  std::vector<int32_t> targets;
  size_t index=0;
public:
  using DecoratorNode::DecoratorNode;
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::vector<int32_t>>("target_ids"),
            BT::OutputPort<std::vector<int32_t>>("current_target")};
  }

  BT::NodeStatus tick() override
  {
    if(status()==BT::NodeStatus::IDLE) {
      targets=getInput<std::vector<int32_t>>("target_ids").value();
      index=0;
    }
    if(index==targets.size()) {return BT::NodeStatus::SUCCESS;}
    setStatus(BT::NodeStatus::RUNNING);
    setOutput("current_target",std::vector<int32_t>{targets[index]});
    const auto result=child_node_->executeTick();
    if(result!=BT::NodeStatus::SUCCESS) {return result;}
    resetChild();
    ++index;
    return index==targets.size()?BT::NodeStatus::SUCCESS:BT::NodeStatus::RUNNING;
  }
};

class Task2BPlan : public BT::DecoratorNode
{
  Coordinator & n;
  std::map<std::string, std::string> states;
  std::map<std::string, rclcpp::Time> retries;
  std::vector<const Json *> batch;
  bool live_update_pending=false;
  unsigned sequence=0;
  unsigned round=0;
  Clock::time_point input_deadline{};
  std::filesystem::path round_directory;

  void publishPlan()
  {
    if(!n.c.contains("task2b_plan")) {return;}
    const auto path=n.directory/"task2b-active-plan.json";
    Json active=Json::array(),active_states=Json::object();
    for(auto task:n.c.at("task2b_plan")) {
      const auto name=task.at("id").get<std::string>();
      if(states.count(name) && states.at(name)=="succeeded") {continue;}
      Json dependencies=Json::array();
      for(const auto & dep:task.at("requires_success")) {
        const auto id=dep.get<std::string>();
        if(!states.count(id) || states.at(id)!="succeeded") {dependencies.push_back(dep);}
      }
      task["requires_success"]=dependencies;
      active.push_back(task);
      if(states.count(name)) {active_states[name]=states.at(name);}
    }
    std::ofstream(path.string()+".tmp") << Json{{"round",round},{"tasks",active},{"states",active_states}}.dump() << '\n';
    std::filesystem::rename(path.string()+".tmp",path);
  }

  void reportRound(bool complete, bool paused=false)
  {
    Json result{{"round",round},{"success",complete},{"states",states}};
    if(paused) {result["paused"]=true;result["reason"]=n.reason;}
    std::ofstream(round_directory/"result.tmp") << result.dump() << '\n';
    std::filesystem::rename(round_directory/"result.tmp",round_directory/"result.json");
    n.event("TASK2B_ROUND_FINISHED",result);
  }
  void record(const Json & task, const std::string & state, const std::string & reason)
  {
    const auto name=task.at("id").get<std::string>();
    states[name]=state;
    if(state=="succeeded" || state=="canceled") {retries.erase(name);}
    Json details{{"id",task.at("id")},{"target_id",task.at("target_id")},{"state",state},{"reason",reason}};
    if(round) {details["round"]=round;}
    if(state!="running") {n.task2b_results.push_back(details);}
    n.event("TASK2B_TASK",details);
    publishPlan();
  }

  void refreshCompletions()
  {
    if(!round || !n.c.contains("task2b_plan")) {return;}
    std::ifstream input(n.directory/"rescue-fleet-status.json");
    if(!input) {return;}
    const auto status=Json::parse(input,nullptr,false);
    if(status.is_discarded() || status.value("session_id",std::string())!=n.directory.filename().string() ||
       status.value("instruction_revision",0u)!=round) {return;}
    const auto completed=status.value("completed_target_ids",std::vector<int32_t>{});
    for(const auto & task:n.c.at("task2b_plan")) {
      const auto name=task.at("id").get<std::string>();
      const auto id=task.at("target_id").get<int32_t>();
      if(states.count(name) && states.at(name)=="running" &&
         std::find(completed.begin(),completed.end(),id)!=completed.end()) {record(task,"succeeded","");}
    }
  }
public:
  Task2BPlan(const std::string & name,const BT::NodeConfig & config,Coordinator & node)
  : DecoratorNode(name,config), n(node) {}
  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    refreshCompletions();
    if(n.c.value("task2b_interactive",false) && n.c.contains("task2b_plan") && round &&
       (std::filesystem::exists(n.directory/("task2b-round-"+std::to_string(round+1))/"task2b-submitted.json") ||
        std::filesystem::exists(n.directory/("task2b-round-"+std::to_string(round+1))/"finish"))) {
      const auto next=n.directory/("task2b-round-"+std::to_string(round+1));
      if(std::filesystem::exists(next/"task2b-submitted.json")) {
        Json updated,delta=Json::object();
        {std::ifstream input(next/"task2b-submitted.json");input >> updated;}
        if(std::filesystem::exists(next/"task2b-update.json")) {
          std::ifstream input(next/"task2b-update.json");input >> delta;
        }
        const auto changed=delta.value("changed_target_ids",std::vector<int32_t>{});
        const bool live=!batch.empty() || live_update_pending;
        reportRound(false,true);
        std::set<std::string> retained;
        for(const auto & task:updated) {retained.insert(task.at("id").get<std::string>());}
        for(const auto & task:n.c.at("task2b_plan")) {
          const auto name=task.at("id").get<std::string>();
          if(!retained.count(name) && (!states.count(name) || states.at(name)!="succeeded")) {
            record(task,"canceled","Canceled by a new instruction");
          }
        }
        for(auto it=states.begin();it!=states.end();) {
          if(!retained.count(it->first)) {retries.erase(it->first);it=states.erase(it);} else {++it;}
        }
        batch.clear();
        n.c["task2b_plan"]=updated;
        ++round;round_directory=next;
        for(const auto & task:n.c.at("task2b_plan")) {
          const auto name=task.at("id").get<std::string>();
          const auto id=task.at("target_id").get<int32_t>();
          if(!states.count(name) || std::find(changed.begin(),changed.end(),id)!=changed.end()) {
            states[name]=live?"running":"pending";retries.erase(name);
          }
          if(live && states.at(name)!="succeeded") {batch.push_back(&task);}
        }
        if(live) {
          live_update_pending=true;
          delta["tasks"]=updated;delta["revision"]=round;
          const auto path=n.directory/"task2b-live-update.json";
          std::ofstream(path.string()+".tmp") << delta.dump() << '\n';
          std::filesystem::rename(path.string()+".tmp",path);
        }
        publishPlan();
        n.event("TASK2B_PLAN_UPDATED",{{"round",round},{"tasks",updated},{"live",live}});
      } else {
      resetChild();
      if(!n.task_stop_confirmed) {n.reason="Replacement instruction blocked: old task stop unconfirmed";return BT::NodeStatus::FAILURE;}
      for(const auto & task:n.c.at("task2b_plan")) {
        const auto state=states.find(task.at("id").get<std::string>());
        if(state==states.end() || state->second=="pending" || state->second=="running") {
          const auto completed=n.stopped_task_result.value("completed_target_ids",std::vector<int32_t>{});
          const auto id=task.at("target_id").get<int32_t>();
          const bool done=std::find(completed.begin(),completed.end(),id)!=completed.end();
          record(task,done?"succeeded":"interrupted",done?"":"Superseded by a new instruction");
        }
      }
      reportRound(std::all_of(states.begin(),states.end(),[](const auto & state) {return state.second=="succeeded";}));
      batch.clear();states.clear();retries.clear();n.c.erase("task2b_plan");input_deadline={};
      }
    }
    if (!n.c.contains("task2b_plan") && n.c.value("task2b_interactive",false)) {
      if (input_deadline == Clock::time_point{}) {
        input_deadline = Clock::now() + std::chrono::seconds(900);
        round_directory=n.directory/("task2b-round-"+std::to_string(++round));
        std::filesystem::create_directory(round_directory);
        std::ofstream(n.directory/"task2b-ready").close();
        n.event("TASK2B_WAITING_FOR_INSTRUCTION",{{"timeout_s",n.persistent()?0:900},{"round",round}});
      }
      if (std::filesystem::exists(round_directory/"finish")) {return BT::NodeStatus::SUCCESS;}
      if (!n.persistent() && Clock::now() >= input_deadline) {
        if(round>1) {return BT::NodeStatus::SUCCESS;}
        n.reason="Task 2B instruction timed out";
        return BT::NodeStatus::FAILURE;
      }
      std::ifstream input(round_directory/"task2b-submitted.json");
      if (!input) {
        return BT::NodeStatus::RUNNING;
      }
      n.c["task2b_plan"]=Json::parse(input);
      // Each submitted command has its own action budget and another idle window.
      double extra=900.;
      for(const auto & task:n.c.at("task2b_plan")) {
        extra+=2*n.c.at("task_timeout_s").at(task.at("kind")=="single"?"single_rescue":"cooperative_rescue").get<double>();
      }
      n.c["execution_timeout_s"]=n.c.at("execution_timeout_s").get<double>()+extra;
    }
    const auto & plan=n.c.at("task2b_plan");
    const auto & bb=config().blackboard;
    if(states.empty()) {
      Json saved=Json::object(),delta=Json::object();
      if(std::filesystem::exists(n.directory/"task2b-active-plan.json")) {
        std::ifstream input(n.directory/"task2b-active-plan.json");input >> saved;
      }
      if(std::filesystem::exists(round_directory/"task2b-update.json")) {
        std::ifstream input(round_directory/"task2b-update.json");input >> delta;
      }
      const auto changed=delta.value("changed_target_ids",std::vector<int32_t>{});
      for(const auto & task:plan) {states.emplace(task.at("id").get<std::string>(),"pending");}
      for(const auto & task:plan) {
        const auto id=task.at("target_id").get<int32_t>();
        const auto name=task.at("id").get<std::string>();
        if(std::find(changed.begin(),changed.end(),id)==changed.end() &&
           saved.value("states",Json::object()).value(name,std::string())=="succeeded") {states[name]="succeeded";}
      }
      publishPlan();
      n.event("TASK2B_STARTED",{{"tasks",plan}});
    }
    if(batch.empty() && !live_update_pending) {
      std::vector<int32_t> ids;
      for(const auto & task:plan) {
        const auto name=task.at("id").get<std::string>();
        if(states.at(name)!="pending" || (retries.count(name) && n.now()<retries.at(name))) {continue;}
        ids.push_back(task.at("target_id").get<int32_t>());batch.push_back(&task);
      }
      if(batch.empty()) {
        if(std::any_of(retries.begin(),retries.end(),[&](const auto & retry) {
          return states.at(retry.first)=="pending" && n.now()<retry.second;
        })) {return BT::NodeStatus::RUNNING;}
        const bool complete=std::all_of(states.begin(),states.end(),[](const auto & item) {return item.second=="succeeded";});
        if(round) {
          reportRound(complete);
          states.clear();
          retries.clear();
          n.c.erase("task2b_plan");
          input_deadline={};
          return BT::NodeStatus::RUNNING;
        }
        if(!complete) {n.reason="Task 2B has failed or blocked tasks";}
        return complete?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
      }
      bb->set("b_action",std::string("fleet_rescue"));
      Json specifications=Json::array(), completed=Json::array();
      for(const auto * task:batch) {specifications.push_back(*task);}
      for(const auto & task:plan) {
        if(states.at(task.at("id").get<std::string>())=="succeeded") {completed.push_back(task.at("target_id"));}
      }
      bb->set("b_options",Json{{"tasks",specifications},{"completed_target_ids",completed},{"revision",round}});
      bb->set("b_targets",ids);
      bb->set("b_request",std::string("2b-")+std::to_string(++sequence));
      bb->set("b_outcome",Json::object());
      for(const auto * task:batch) {record(*task,"running","");}
    }

    setStatus(BT::NodeStatus::RUNNING);
    const auto status=child_node_->executeTick();
    if(status==BT::NodeStatus::RUNNING) {return status;}
    const auto outcome=bb->get<Json>("b_outcome");
    const auto completed=outcome.value("completed_target_ids",std::vector<int32_t>{});
    const bool safe=outcome.value("safe_to_continue",false);
    for(const auto * task:batch) {
      const auto id=task->at("target_id").get<int32_t>();
      const auto name=task->at("id").get<std::string>();
      if(states.at(name)=="succeeded") {continue;}
      const bool current=outcome.value("instruction_revision",round)==round;
      const bool done=current && std::find(completed.begin(),completed.end(),id)!=completed.end();
      if(!done && safe && (!retries.count(name) || (n.persistent() && round==0))) {
        retries.insert_or_assign(name,n.now()+(n.persistent()?n.retryDelay():rclcpp::Duration::from_seconds(0.)));
        states[name]="pending";
        n.event("TASK2B_RETRY",{{"round",round},{"id",name},{"target_id",id},{"reason",outcome.value("reason",n.reason)}});
        continue;
      }
      record(*task,done?"succeeded":"failed",done?"":outcome.value("reason",n.reason));
    }
    bool dependency_changed;
    do {
      dependency_changed=false;
      for(const auto & task:plan) {
        if(states.at(task.at("id").get<std::string>())!="failed") {continue;}
        for(const auto & dependency:task.at("requires_success")) {
          const auto state=states.at(dependency.get<std::string>());
          if(state=="failed" || state=="blocked") {
            record(task,"blocked","Prerequisite task failed");dependency_changed=true;break;
          }
        }
      }
    } while(dependency_changed);
    batch.clear();live_update_pending=false;resetChild();
    if(!safe && status!=BT::NodeStatus::SUCCESS) {
      for(const auto & task:plan) {
        if(states.at(task.at("id").get<std::string>())=="pending") {record(task,"blocked","Prior action did not finish cleanly");}
      }
      if(round && n.persistent()) {reportRound(false,true);}
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void halt() override
  {
    DecoratorNode::halt();
    if(!states.empty()) {
      for(const auto & task:n.c.at("task2b_plan")) {
        const auto & state=states.at(task.at("id").get<std::string>());
        if(state=="running") {record(task,"interrupted",n.reason);}
        else if(state=="pending") {record(task,"blocked","Mission interrupted");}
      }
    }
    batch.clear();states.clear();sequence=0;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGINT, [](int) {interrupted = 1;});
  std::signal(SIGTERM, [](int) {interrupted = 1;});
  std::shared_ptr<Coordinator> n;
  std::optional<BT::Tree> tree;
  bool success = false;
  try {
    n = std::make_shared<Coordinator>();
    {
      auto binary=n->c.value("task_server_executable",(fs::read_symlink("/proc/self/exe").parent_path()/"task_executor").string());
      n->exploration_task_server.launch({binary,"--ros-args","-p","config:="+n->config.string(),"-p","task_name:=explore","-r","__node:=explore_task_executor"},n->directory/"exploration-task.log");
    }
    if(n->c.at("rescue_enabled").get<bool>()) {
      auto binary=n->c.value("task_server_executable",(fs::read_symlink("/proc/self/exe").parent_path()/"task_executor").string());
      n->search_task_server.launch({binary,"--ros-args","-p","config:="+n->config.string(),"-p","task_name:=find_targets","-r","__node:=find_targets_task_executor"},n->directory/"find-targets-task.log");
      n->single_task_server.launch({binary,"--ros-args","-p","config:="+n->config.string(),"-p","task_name:=single_rescue","-r","__node:=single_rescue_task_executor"},n->directory/"single_rescue-task.log");
      if(n->c.value("fleet_rescue",false)) {
        n->fleet_rescue_server.launch({binary,"--ros-args","-p","config:="+n->config.string(),"-p","task_name:=fleet_rescue","-r","__node:=fleet_rescue_task_executor"},n->directory/"fleet-rescue-task.log");
      }
      if(n->c.at("cooperative").get<bool>()) {n->joint_task_server.launch({binary,"--ros-args","-p","config:="+n->config.string(),"-p","task_name:=cooperative_rescue","-r","__node:=cooperative_rescue_task_executor"},n->directory/"cooperative_rescue-task.log");}
    }
    BT::BehaviorTreeFactory f;
    f.registerBuilder<AwaitMappingReady>("AwaitMappingReady", [&n](auto & name, auto & config) {return std::make_unique<AwaitMappingReady>(name, config, *n);});
    f.registerBuilder<MissionStage>("MissionStage", [&n](auto & name, auto & config) {return std::make_unique<MissionStage>(name, config, *n);});
    f.registerBuilder<EnableLocalization>("EnableLocalization", [&n](auto & name, auto & config) {return std::make_unique<EnableLocalization>(name, config, *n);});
    f.registerBuilder<AwaitFrontier>("AwaitFrontier", [&n](auto & name, auto & config) {return std::make_unique<AwaitFrontier>(name, config, *n);});
    f.registerBuilder<ExecuteTask>("ExecuteTask",[&n](const auto & name,const auto & config){return std::make_unique<ExecuteTask>(name,config,*n);});
    f.registerBuilder<RetryMissionStage>("RetryMissionStage",[&n](const auto & name,const auto & config) {
      return std::make_unique<RetryMissionStage>(name,config,*n);
    });
    f.registerNodeType<ForEachCooperativeTarget>("ForEachCooperativeTarget");
    f.registerBuilder<Task2BPlan>("Task2BPlan",[&n](const auto & name,const auto & config){return std::make_unique<Task2BPlan>(name,config,*n);});
    f.registerSimpleCondition("PersistentMission",[&n](BT::TreeNode &) {
      return n->persistent()?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    });
    f.registerSimpleCondition("Task2BEnabled",[&n](BT::TreeNode &) {
      return (n->c.contains("task2b_plan") || n->c.value("task2b_interactive",false))?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    });
    f.registerSimpleCondition("RescueEnabled", [&n](BT::TreeNode &) {return n->c.at("rescue_enabled").get<bool>() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;});
    f.registerSimpleCondition("MissionStageEnabled", [&n](BT::TreeNode & node) {
      const std::vector<std::string> stages{"mapping","target_search","rescue","task2b"};
      const auto requested=std::find(stages.begin(),stages.end(),n->selected_stage);
      const auto current=std::find(stages.begin(),stages.end(),node.getInput<std::string>("stage").value());
      return current!=stages.end() && (requested==stages.end() || requested<=current)
        ?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
    }, {BT::InputPort<std::string>("stage")});
    f.registerSimpleCondition("JointMappingEnabled", [&n](BT::TreeNode &) {return n->c.value("joint_mapping",false) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;});
    f.registerSimpleCondition("FleetRescueEnabled", [&n](BT::TreeNode &) {
      return n->c.value("fleet_rescue",false) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    f.registerSimpleCondition("CooperativeEnabled", [&n](BT::TreeNode &) {return n->c.at("cooperative").get<bool>() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;});
    f.registerSimpleCondition("RescueTargetAvailable", [&n](BT::TreeNode & node) {
      const auto type=node.getInput<std::string>("type").value();
      const auto & missing=n->missing_targets.value();
      const auto & required=n->c.at("required_targets");
      std::vector<int32_t> ids;
      for(const auto & target:required) {
        const auto kind=target.at("type").get<std::string>();
        if((type=="any" || type==kind) && (kind!="cooperative" || n->c.at("cooperative").get<bool>()) &&
          std::none_of(missing.begin(),missing.end(),[&](const Json & absent) {
            return absent.at("id")==target.at("id") && absent.at("type")==target.at("type");
          })) {ids.push_back(target.at("id").get<int32_t>());}
      }
      if(type=="any" && ids.empty()) {n->reason="No rescue targets localized";}
      if(std::as_const(node).config().output_ports.count("target_ids")) {node.setOutput("target_ids",ids);}
      return ids.empty()?BT::NodeStatus::FAILURE:BT::NodeStatus::SUCCESS;
    },{BT::InputPort<std::string>("type"),BT::OutputPort<std::vector<int32_t>>("target_ids")});
    f.registerSimpleCondition("MapAreaSufficient", [&n](BT::TreeNode &) {
      const double required = n->c.value("mapping", Json::object()).value("min_known_area_m2", 18.0);
      const bool fresh = n->valid_map && Clock::now()-n->map_received < std::chrono::seconds(5);
      const bool okay = fresh && n->known_area+1e-6 >= required;
      n->mapping_accepted = okay;
      n->event(okay ? "MAPPING_AREA_READY" : "MAPPING_AREA_INSUFFICIENT",
        {{"known_area_m2", n->known_area}, {"required_area_m2", required}, {"map_fresh", fresh}, {"supplements", n->mapping_supplements}});
      if (!okay) {n->reason = "Mapping incomplete: known area " + std::to_string(n->known_area) +
        " m2 below required " + std::to_string(required) + " m2, or map unavailable/stale";}
      else {n->reason.clear();}
      return okay ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    f.registerSimpleAction("BeginMappingSupplement", [&n](BT::TreeNode &) {
      if (n->mapping_supplements >= n->c.value("mapping", Json::object()).value("supplement_attempts", 3)) {return BT::NodeStatus::FAILURE;}
      ++n->mapping_supplements;return BT::NodeStatus::SUCCESS;
    });
    f.registerSimpleCondition("MappingAccepted", [&n](BT::TreeNode &) {
      return n->mapping_accepted ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    auto blackboard = BT::Blackboard::create();
    blackboard->set("mapping_attempts", n->c.value("mapping", Json::object()).value("supplement_attempts", 3)+1);
    blackboard->set("localization_attempts", n->c.value("localization",Json::object()).value("startup_attempts",2));
    tree.emplace(f.createTreeFromFile(n->c.at("tree").get<std::string>(), blackboard));
    auto begin = n->now();
    bool waiting_for_operator=n->operator_start;
    if(waiting_for_operator) {n->event("WAITING_FOR_OPERATOR_STAGE");}
    while (rclcpp::ok()) {
      rclcpp::spin_some(n);
      if (interrupted || n->cancel) {n->reason = "Mission canceled"; break;}
      if(!n->requested_stage.empty()) {
        const auto stage=n->requested_stage;
        n->stage_switching=true;
        tree->haltTree();
        n->requested_stage.clear();
        if(!n->task_stop_confirmed) {
          waiting_for_operator=true;
          n->stage_control_error="Previous task stop unconfirmed; stage was not started";
          n->event("STAGE_REJECTED",{{"stage",stage},{"reason",n->stage_control_error}});
        } else {
          const auto id=tree->subtrees.front()->tree_ID;
          n->selected_stage=stage;
          tree.emplace(f.createTree(id,blackboard));
          n->stage_control_error.clear();n->reason.clear();
          n->task_retry_blocked=false;waiting_for_operator=false;
          n->event("STAGE_STARTED",{{"stage",stage}});
        }
        n->stage_switching=false;
      }
      if (!n->healthy()) {break;}
      if (!n->persistent() && (n->now()-begin).seconds() > n->c.at("execution_timeout_s").get<double>()) {
        n->reason = "Mission ROS budget exhausted"; break;
      }
      if (!waiting_for_operator) {
        const auto status=tree->tickExactlyOnce();
        if (status==BT::NodeStatus::SUCCESS) {success=true;break;}
        if (status==BT::NodeStatus::FAILURE) {
          if(!n->persistent()) {break;}
          tree->haltTree();
          waiting_for_operator=true;
          n->event("MISSION_PAUSED",{{"reason",n->reason}});
          if(n->task_retry_blocked) {n->stopNavigation();}
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  } catch (const std::exception & error) {
    if (n) {n->reason = error.what();} else {std::cerr << error.what() << std::endl;}
  }
  if (n) {n->event("FINISHED", {{"success", success}});}
  if (tree) {tree->haltTree();}
  if (n) {
    n->exploration_task_server.stop();n->search_task_server.stop();n->single_task_server.stop();n->joint_task_server.stop();n->fleet_rescue_server.stop();
    for(const std::string task:{"explore","find_targets","single_rescue","cooperative_rescue","fleet_rescue"}) {n->stopOwnedProcess(n->directory/("task-"+task+"-worker-process.json"),"CLEANUP_ORPHAN_TASK_BACKEND");}
    n->stopNavigation();
    if(success && (std::any_of(n->rescue_results.begin(),n->rescue_results.end(),[&](const Json & outcome) {
      if(outcome.at("stage")=="2B" || outcome.at("success")==true) {return false;}
      if(!n->persistent()) {return true;}
      for(const auto & id:outcome.at("target_ids")) {
        if(std::none_of(n->rescue_results.begin(),n->rescue_results.end(),[&](const Json & later) {
          const auto & ids=later.at("completed_target_ids");
          return later.at("stage")==outcome.at("stage") && later.at("task")==outcome.at("task") &&
            std::find(ids.begin(),ids.end(),id)!=ids.end();
        })) {return true;}
      }
      return false;
    }) || std::any_of(n->task2b_results.begin(),n->task2b_results.end(),[](const Json & outcome) {
      return outcome.at("state")!="succeeded" && outcome.at("state")!="interrupted" && outcome.at("state")!="canceled";
    }))) {success=false;n->reason="One or more requested rescue targets were not completed";}
    Json result{{"success", success}, {"reason", success ? "Completed" : n->reason}, {"scheduler", "fixed_rules"}, {"sim_time", n->now().seconds()}, {"rescue_results",n->rescue_results}};
    if(n->c.contains("task2b_plan") || n->c.value("task2b_interactive",false)) {result["task2b_results"]=n->task2b_results;}
    if(n->missing_targets) {
      result["missing_targets"]=*n->missing_targets;
      if(success && !n->missing_targets->empty()) {result["reason"]="Completed with unlocalized targets";}
    }
    n->event("RESULT", result); writeJson(n->directory/"mission-result.json", result);
  }
  tree.reset(); n.reset();
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return success ? 0 : 1;
}
