#include <iostream>
#include <map>
#include <cstdlib>
#include <algorithm>
#include <set>
#include <sys/file.h>
#include "mission_process.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "edgeai_mission/action/execute_task.hpp"

using Task = edgeai_mission::action::ExecuteTask;
using TaskHandle = rclcpp_action::ServerGoalHandle<Task>;

class TaskExecutor : public rclcpp::Node
{
public:
  Json c;
  fs::path config, directory;
  std::string task, reason;
  std::shared_ptr<TaskHandle> active;
  int rescue_lock{-1};
  rclcpp_action::Server<Task>::SharedPtr server;
  Child worker;
  std::string feedback_phase;
  std::string logged_operation;
  Clock::time_point feedback_at{};
  std::map<std::string, std::pair<std::string, Clock::time_point>> feedback_seen;
  void feedback(const std::string & phase, const Json & details=Json::object())
  {
    const auto now=Clock::now();
    const auto profile=std::getenv("EDGEAI_RUNTIME_PROFILE");
    const auto interval=std::chrono::seconds(profile && std::string(profile)=="performance" ? 5 : 1);
    const auto payload=details.dump();
    const auto key=phase+(details.empty() ? ":start" : ":result");
    auto previous=feedback_seen.find(key);
    if(previous!=feedback_seen.end() && previous->second.first==payload &&
       now-previous->second.second<interval && details.value("success",true)) {return;}
    if(phase==feedback_phase && details.empty()) {return;}
    if(phase==feedback_phase && Clock::now()-feedback_at<std::chrono::seconds(1) &&
       !details.value("complete",false) && details.value("success",true)) {return;}
    feedback_phase=phase;feedback_at=Clock::now();
    feedback_seen[key]={payload,now};
    auto message=std::make_shared<Task::Feedback>();message->phase=phase;message->details_json=details.dump();active->publish_feedback(message);
  }
  TaskExecutor() : Node("task_executor")
  {
    config=declare_parameter<std::string>("config", "");
    task=declare_parameter<std::string>("task_name", "single_rescue");
    if(task!="explore" && task!="find_targets" && task!="single_rescue" && task!="cooperative_rescue" && task!="fleet_rescue") {throw std::runtime_error("Unregistered task");}
    c=readJson(config);directory=c.at("directory").get<std::string>();
    server=rclcpp_action::create_server<Task>(this,"/mission/tasks/"+task+"/execute",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal> goal) {
        using Response = rclcpp_action::GoalResponse;
        const bool rescue = task=="single_rescue" || task=="cooperative_rescue" || task=="fleet_rescue";
        const auto & ids=goal->target_ids;
        if(active || rescue_lock>=0 || goal->task_id.empty() || (rescue ? ids.empty() : !ids.empty()) ||
           (task=="cooperative_rescue" && ids.size()!=1)) {return Response::REJECT;}
        const auto targets=c.value("required_targets",Json::array());
        const std::string type=task=="single_rescue"?"normal":"cooperative";
        std::set<int32_t> seen;
        for(const auto id:ids) {
          if(id<0 || !seen.insert(id).second || (!targets.empty() &&
             std::none_of(targets.begin(),targets.end(),[&](const Json & target) {
               return target.at("id")==id && (task=="fleet_rescue" || target.at("type")==type);
             }))) {return Response::REJECT;}
        }
        if(rescue) {
          rescue_lock=open((directory/"rescue-task.lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
          if(rescue_lock<0) {return Response::REJECT;}
          if(flock(rescue_lock,LOCK_EX|LOCK_NB)!=0) {close(rescue_lock);rescue_lock=-1;return Response::REJECT;}
        }
        return Response::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<TaskHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<TaskHandle> handle) {active=handle;});
  }
};

class TaskUnit : public BT::StatefulActionNode
{
  TaskExecutor & n;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client;
  std::optional<rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture> pending;
  Clock::time_point started;
  std::string op;
public:
  TaskUnit(const std::string & name,const BT::NodeConfig & config,TaskExecutor & node)
  : StatefulActionNode(name,config),n(node) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("operation")};}
  BT::NodeStatus onStart() override
  {
    op=getInput<std::string>("operation").value();started=Clock::now();pending.reset();
    if(!client) {client=n.create_client<std_srvs::srv::Trigger>("/mission/tasks/"+n.task+"/units/"+op);}
    n.feedback(op);
    if(op!=n.logged_operation) {
      RCLCPP_DEBUG(n.get_logger(),"TASK_UNIT_STARTED: %s/%s",n.task.c_str(),op.c_str());n.logged_operation=op;
    }
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if(!pending) {
      if(!client->service_is_ready()) {
        if(Clock::now()-started>std::chrono::seconds(15)) {
          n.reason="Unit unavailable: "+op;return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      pending=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future;
      started=Clock::now();
      return BT::NodeStatus::RUNNING;
    }
    if(pending->wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      if((op=="check_rescue" || (n.task=="single_rescue" &&
          (op=="advance_rescues" || op=="dispatch_rescues"))) &&
         Clock::now()-started>std::chrono::seconds(10)) {
        client->prune_pending_requests();pending.reset();
        config().blackboard->set("retry_kind",std::string("unit_timeout"));
        n.reason="Rescue condition check did not respond within 10 wall seconds";
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    auto response=pending->get();pending.reset();auto data=Json::parse(response->message);
    n.feedback(op,data);
    for(const std::string key:{"complete","needs_correction"}) {
      if(data.contains(key)) {config().blackboard->set(key,data.at(key).get<bool>());}
    }
    config().blackboard->set("retry_kind",data.value("category",std::string("failure")));
    if(!response->success) {n.reason=data.value("reason",op+" failed");}
    return response->success?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  }
  void onHalted() override
  {
    // Services do not support cancel. The owning task halts and reaps the
    // entire backend before releasing its Action slot; no next unit is sent.
    if(client) {client->prune_pending_requests();}pending.reset();
  }
};

class UntilDone : public BT::DecoratorNode
{
public:
  UntilDone(const std::string & name,const BT::NodeConfig & config):DecoratorNode(name,config) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    const auto status=child_node_->executeTick();
    if(status==BT::NodeStatus::RUNNING) {return status;}
    resetChild();
    if(status==BT::NodeStatus::FAILURE) {return status;}
    return config().blackboard->get<bool>("complete")?BT::NodeStatus::SUCCESS:BT::NodeStatus::RUNNING;
  }
};

class RetryTask : public BT::DecoratorNode
{
  unsigned failures=0;
public:
  RetryTask(const std::string & name,const BT::NodeConfig & config):DecoratorNode(name,config) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<unsigned>("attempts",3u, "Maximum attempts")};}
  BT::NodeStatus tick() override
  {
    if(status()==BT::NodeStatus::IDLE) {failures=0;}
    setStatus(BT::NodeStatus::RUNNING);
    auto result=child_node_->executeTick();
    if(result!=BT::NodeStatus::FAILURE) {return result;}
    resetChild();
    const auto kind=config().blackboard->get<std::string>("retry_kind");
    if(kind=="fatal" || kind=="budget_exhausted" || kind=="unit_timeout") {return BT::NodeStatus::FAILURE;}
    if(kind!="target_updated") {++failures;}
    return failures>=getInput<unsigned>("attempts").value()?BT::NodeStatus::FAILURE:BT::NodeStatus::RUNNING;
  }
};

int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  std::signal(SIGINT,[](int){interrupted=1;});std::signal(SIGTERM,[](int){interrupted=1;});
  auto n=std::make_shared<TaskExecutor>();
  BT::BehaviorTreeFactory factory;
  factory.registerBuilder<TaskUnit>("TaskUnit",[&n](const auto & name,const auto & config){return std::make_unique<TaskUnit>(name,config,*n);});
  factory.registerNodeType<UntilDone>("UntilDone");factory.registerNodeType<RetryTask>("RetryTask");
  factory.registerSimpleCondition("TaskDone",[](BT::TreeNode & node){return std::as_const(node).config().blackboard->get<bool>("complete")?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;});
  factory.registerSimpleCondition("CorrectionNeeded",[](BT::TreeNode & node){return std::as_const(node).config().blackboard->get<bool>("needs_correction")?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;});
  factory.registerSimpleCondition("TaskErrorIs",[](BT::TreeNode & node){
    return node.getInput<std::string>("category").value()==std::as_const(node).config().blackboard->get<std::string>("retry_kind")?
      BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  },{BT::InputPort<std::string>("category")});
  std::optional<BT::Tree> tree;
  Clock::time_point begin;
  bool finished=false,okay=false;
  while(rclcpp::ok() && !interrupted) {
    rclcpp::spin_some(n);
    if(n->active) {
      try {
        if(!tree) {
          n->reason.clear();finished=false;okay=false;begin=Clock::now();
          n->feedback_seen.clear();n->feedback_phase.clear();n->logged_operation.clear();
          fs::remove(n->directory/("task-"+n->task+"-worker-result.json"));
          if(n->task=="explore") {fs::remove(n->directory/"exploration-result.json");}
          if(n->task=="find_targets") {fs::remove(n->directory/"target-search-result.json");}
          const auto & ids=n->active->get_goal()->target_ids;
          std::vector<std::string> command{"python3","-u",n->c.at("unit_worker_script").get<std::string>(),
              "--task",n->task,"--config",n->config.string()};
          if(!ids.empty()) {
            command.push_back("--target-ids");
            for(const auto id:ids) {command.push_back(std::to_string(id));}
            fs::remove(n->directory/(n->task=="single_rescue"?"rescue-result.json":
              n->task=="fleet_rescue"?"fleet-rescue-result.json":"cooperative-result.json"));
          }
          n->worker.launch(command,n->directory/(n->task=="explore"?"fleet-exploration.log":n->task=="find_targets"?"target-search.log":n->task=="single_rescue"?"rescue.log":n->task=="fleet_rescue"?"fleet-rescue.log":"cooperative.log"));
          writeJson(n->directory/("task-"+n->task+"-worker-process.json"),{{"pid",n->worker.pid},{"start_ticks",processStart(n->worker.pid)}});
          tree.emplace(factory.createTreeFromFile(n->c.at("task_trees").at(n->task).get<std::string>()));
          tree->rootBlackboard()->set("complete",false);tree->rootBlackboard()->set("needs_correction",false);
          tree->rootBlackboard()->set("retry_kind",std::string("failure"));
          const auto attempts=n->c.value("task_attempts",Json::object()).value(n->task,n->task=="single_rescue"?3u:4u);
          if(attempts<1 || attempts>20) {throw std::runtime_error("Task attempts must be in 1..20");}
          tree->rootBlackboard()->set("task_attempts",attempts);
          const auto nav_attempts=n->c.value("task_navigation_attempts",Json::object()).value(n->task,3u);
          if(nav_attempts<1 || nav_attempts>20) {throw std::runtime_error("Navigation attempts must be in 1..20");}
          tree->rootBlackboard()->set("navigation_attempts",nav_attempts);
        }
        if(n->active->is_canceling()) {n->reason="Task canceled";finished=true;}
        const auto budgets=n->c.value("task_wall_timeout_s",Json::object());
        const auto budget=budgets.value(n->task,n->c.at("wall_timeout_s").get<double>());
        if(std::chrono::duration<double>(Clock::now()-begin).count()>budget) {n->reason="Task wall budget exhausted";finished=true;okay=false;}
        if(!finished && n->worker.done()) {n->reason="Unit backend exited unexpectedly";finished=true;}
        if(!finished) {
          auto status=tree->tickExactlyOnce();finished=status!=BT::NodeStatus::RUNNING;okay=status==BT::NodeStatus::SUCCESS;
        }
      } catch(const std::exception & e) {n->reason=e.what();finished=true;okay=false;}
      if(finished) {
        if(tree) {tree->haltTree();}n->worker.stop();
        fs::remove(n->directory/("task-"+n->task+"-worker-process.json"));
        const auto path=n->directory/("task-"+n->task+"-worker-result.json");
        auto data=fs::exists(path)?readJson(path):Json{{"success",false},{"reason","No worker cleanup result"}};
        data["safe_to_continue"]=data.value("cleanup_ok",false) && !data.value("fatal",false) &&
          tree && tree->rootBlackboard()->get<std::string>("retry_kind")!="fatal";
        okay=okay && n->worker.success() && data.value("success",false);
        auto result=std::make_shared<Task::Result>();
        result->task_id=n->active->get_goal()->task_id;
        result->target_ids=n->active->get_goal()->target_ids;
        result->completed_target_ids=data.value("completed_target_ids",std::vector<int32_t>{});
        data["stage_completed"]=okay;
        const std::set<int32_t> requested(result->target_ids.begin(),result->target_ids.end());
        const std::set<int32_t> completed(result->completed_target_ids.begin(),result->completed_target_ids.end());
        okay=okay && (n->task=="fleet_rescue" ? std::includes(completed.begin(),completed.end(),requested.begin(),requested.end()) : requested==completed);
        result->success=okay;
        if(!okay && data.at("stage_completed")==true) {n->reason="Requested rescue targets incomplete";}
        result->reason=okay?"Completed":n->reason.empty()?data.value("reason","Task failed"):n->reason;
        result->result_json=data.dump();
        if(n->rescue_lock>=0) {close(n->rescue_lock);n->rescue_lock=-1;}
        if(n->active->is_canceling()) {n->active->canceled(result);}else if(okay) {n->active->succeed(result);}else {n->active->abort(result);}
        n->active.reset();tree.reset();
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if(tree) {tree->haltTree();}n->worker.stop();
  fs::remove(n->directory/("task-"+n->task+"-worker-process.json"));
  if(n->rescue_lock>=0) {close(n->rescue_lock);}
  if(n->active) {
    auto result=std::make_shared<Task::Result>();result->reason="Task server stopped";
    result->task_id=n->active->get_goal()->task_id;result->target_ids=n->active->get_goal()->target_ids;
    n->active->abort(result);
  }
  n.reset();if(rclcpp::ok()) {rclcpp::shutdown();}return 0;
}
