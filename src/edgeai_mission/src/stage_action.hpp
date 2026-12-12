// Stage BT adapters use ROS interfaces; the local runtime owns processes/files.
class StageCall : public BT::StatefulActionNode
{
protected:
  using Action=edgeai_interfaces::action::ManageStage;
  using Handle=rclcpp_action::ClientGoalHandle<Action>;
  Coordinator & n;
  std::string operation;
  rclcpp_action::Client<Action>::SharedPtr client;
  std::shared_future<Handle::SharedPtr> sent;
  Handle::SharedPtr handle;
  std::shared_future<Handle::WrappedResult> result;
  Clock::time_point started;
  rclcpp::Time execution_started{0,0,RCL_ROS_TIME};
  Json details=Json::object();
  bool localization=false;
  double budget=300., grace=40., connection=15.;

  BT::NodeStatus begin(const std::string & op)
  {
    operation=op;started=Clock::now();sent={};result={};handle.reset();details=Json::object();
    const auto settings=n.c.value("stage_management",Json::object());
    connection=settings.value("connection_timeout_s",15.);
    grace=settings.value("response_grace_s",40.);
    budget=settings.value("operation_timeout_s",Json::object()).value(operation,
      operation=="start_localization"?n.c.value("localization",Json::object()).value("startup_timeout_s",240.):300.);
    client=rclcpp_action::create_client<Action>(&n,"/mission/stages/manage");
    n.event(localization?"LOCALIZATION_STARTING":"STAGE_STARTED",{{"step",operation}});
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus poll()
  {
    if(!sent.valid()) {
      if(!client->action_server_is_ready()) {
        if(std::chrono::duration<double>(Clock::now()-started).count()>connection) {
          n.reason="Stage manager unavailable: "+operation;return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      Action::Goal goal;goal.operation=operation;goal.timeout_sec=budget;
      auto options=rclcpp_action::Client<Action>::SendGoalOptions();
      auto *node=&n;
      options.feedback_callback=[node](auto,std::shared_ptr<const Action::Feedback> feedback) {
        if(feedback->details_json.empty()) {return;}
        const auto data=Json::parse(feedback->details_json,nullptr,false);
        if(!data.is_discarded() && data.value("transient_read_error",false)) {
          node->event("LOCALIZATION_STATE_RETRY",{{"reason",data.value("reason","")}});
        }
      };
      sent=client->async_send_goal(goal,options);return BT::NodeStatus::RUNNING;
    }
    if(!handle) {
      if(sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        if(std::chrono::duration<double>(Clock::now()-started).count()>connection*2) {
          onHalted();n.reason="Stage acceptance timed out: "+operation;return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      handle=sent.get();
      if(!handle) {n.reason="Stage operation rejected: "+operation;return BT::NodeStatus::FAILURE;}
      result=client->async_get_result(handle);execution_started=n.now();
    }
    if(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      const bool motion_stage=operation=="supplement_mapping" || operation=="start_localization";
      if(motion_stage ? (n.now()-execution_started).seconds()>budget+grace :
          std::chrono::duration<double>(Clock::now()-started).count()>connection+budget+grace) {
        onHalted();n.reason="Stage result timed out: "+operation;return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    const auto terminal=result.get();
    const bool okay=terminal.code==rclcpp_action::ResultCode::SUCCEEDED && terminal.result->success;
    details=terminal.result->details_json.empty()?Json::object():Json::parse(terminal.result->details_json);
    if(localization) {
      if(okay) {
        n.localization_ready=true;n.runtime_state["localization"]=details;n.runtime_received=Clock::now();
        n.reason.clear();n.event("LOCALIZATION_READY",{{"result",details}});
      }
      else {n.reason="Localization: "+terminal.result->reason;n.event("LOCALIZATION_FAILED",{{"reason",n.reason}});}
    } else {
      n.event("STAGE_FINISHED",{{"step",operation},{"success",okay},{"result",details}});
      if(!okay) {n.reason=operation+": "+terminal.result->reason;}
    }
    return okay?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
  }
public:
  StageCall(const std::string & name,const BT::NodeConfig & config,Coordinator & node)
  : StatefulActionNode(name,config),n(node) {}
  void onHalted() override
  {
    const auto end=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(grace));
    if(!handle && sent.valid()) {
      while(sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<end) {
        rclcpp::spin_some(n.shared_from_this());std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if(sent.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        handle=sent.get();if(handle) {result=client->async_get_result(handle);execution_started=n.now();}
      }
    }
    if(handle && result.valid() && result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      client->async_cancel_goal(handle);
      while(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready && Clock::now()<end) {
        rclcpp::spin_some(n.shared_from_this());std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if(result.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        n.task_stop_confirmed=false;n.task_retry_blocked=true;
        n.event("STAGE_STOP_UNCONFIRMED",{{"step",operation}});
      }
    }
    if(sent.valid() && !handle && sent.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      n.task_stop_confirmed=false;n.task_retry_blocked=true;
      n.event("STAGE_STOP_UNCONFIRMED",{{"step",operation}});
    }
  }
};

class MissionStage : public StageCall
{
public:
  using StageCall::StageCall;
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("step")};}
  BT::NodeStatus onStart() override
  {
    auto step=getInput<std::string>("step").value();
    if(step=="resume_exploration") {n.exploration_done=false;}
    return begin(step);
  }
  BT::NodeStatus onRunning() override {return poll();}
};

class EnableLocalization : public StageCall
{
public:
  using StageCall::StageCall;
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override
  {
    if(!n.c.value("post_mapping_localization",false) || n.localization_ready) {return BT::NodeStatus::SUCCESS;}
    localization=true;return begin("start_localization");
  }
  BT::NodeStatus onRunning() override {return poll();}
};
