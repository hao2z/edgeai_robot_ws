// Upstream decentralized SLAM with source-tagged anchors and deployment interfaces.
#include <chrono>
#include <cmath>
#include <string>
#include <stdexcept>
#include <nlohmann/json.hpp>
#include "upstream/slam_toolbox_decentralized_multirobot.hpp"
#include "named_laser.hpp"
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <fstream>
#include <cstdio>
#include <deque>
#include <map>
#include <zlib.h>
#include <boost/archive/iterators/base64_from_binary.hpp>
#include <boost/archive/iterators/transform_width.hpp>

class DistributedSlam : public slam_toolbox::DecentralizedMultiRobotSlamToolbox
{
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr graph_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr finalize_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string instance_=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  std::string origin_;
  unsigned epoch_=0,revision_=0;
  bool finalized_=false;
  // Common-odom offsets let anchor consumers retain their existing robot-local binding.
  nlohmann::json priors_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr export_;
  rclcpp::TimerBase::SharedPtr alignment_timer_;
  tf2::Transform public_from_local_=tf2::Transform::getIdentity();
  bool aligned_=false;
  std::deque<edgeai_mapping_msgs::msg::LocalizedLaserScan::ConstSharedPtr> pending_peers_;
  std::map<std::string,int64_t> peer_stamps_;
  size_t peer_queue_size_=50;
  void acceptPeer(edgeai_mapping_msgs::msg::LocalizedLaserScan::ConstSharedPtr scan) {
    const auto & header=scan->scan.header;
    const int64_t stamp=rclcpp::Time(header.stamp).nanoseconds();
    if(peer_stamps_.count(header.frame_id) && stamp<=peer_stamps_[header.frame_id]) return;
    localizedScanCallback(scan);peer_stamps_[header.frame_id]=stamp;
  }



  std::string declare_parameter_if_missing(const std::string & key,const std::string & value) {
    if(!has_parameter(key)) declare_parameter<std::string>(key,value);
    return get_parameter(key).as_string();
  }

  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override
  {
    if(finalized_) {
      // A frozen graph still owns localization until handover. Refresh only the
      // source timestamp; never insert or optimize another local/peer scan.
      boost::mutex::scoped_lock lock(map_to_odom_mutex_);
      scan_header=scan->header;
      return;
    }
    // The upstream message prefixes frames; our application already namespaces them.
    // Use a unique Karto sensor name even on older installed Toolbox libraries.
    if(lasers_.find(scan->header.frame_id)==lasers_.end()) {
      try {
        auto metadata=laser_assistant_->toLaserMetadata(*scan);
        std::unique_ptr<karto::LaserRangeFinder> original(metadata.getLaser());
        auto named=edgeai_mapping::namedLaser(*original,scan->header.frame_id);
        auto * laser=named.release();dataset_->Add(laser);
        lasers_.emplace(scan->header.frame_id,laser_utils::LaserMetadata(laser,metadata.isInverted()));
      } catch(const tf2::TransformException & e) {RCLCPP_WARN(get_logger(),"%s",e.what());return;}
    }
    DecentralizedMultiRobotSlamToolbox::laserCallback(scan);
  }


  nlohmann::json snapshot(bool finalized)
  {
    boost::mutex::scoped_lock lock(smapper_mutex_);
    nlohmann::json nodes=nlohmann::json::array();
    const auto * graph=smapper_->getMapper()->GetGraph();
    // Karto creates its graph only after the first accepted laser scan.
    // Gazebo may deliver that scan seconds after lifecycle activation.
    if(graph) {for(const auto & sensor:graph->GetVertices()) {
      for(const auto & item:sensor.second) {
        const auto * scan=item.second->GetObject();
        const auto & odom=scan->GetOdometricPose();const auto & pose=scan->GetCorrectedPose();
        auto sensor_name=scan->GetSensorName().ToString();
        while(!sensor_name.empty() && sensor_name.front()=='/') sensor_name.erase(0,1);
        const auto robot=sensor_name.substr(0,sensor_name.find('/'));
        const auto prior=priors_.value(robot,nlohmann::json::array({0.,0.,0.}));
        const double yaw=prior[2],dx=odom.GetX()-double(prior[0]),dy=odom.GetY()-double(prior[1]);
        nodes.push_back({{"id",scan->GetUniqueId()},{"robot_id",robot},{"sensor_id",sensor_name},
          {"stamp_ns",static_cast<int64_t>(std::llround(scan->GetTime()*1e9))},
          {"odom",{std::cos(yaw)*dx+std::sin(yaw)*dy,-std::sin(yaw)*dx+std::cos(yaw)*dy,odom.GetHeading()-yaw}},
          {"map",{pose.GetX(),pose.GetY(),pose.GetHeading()}}});
      }
    }}
    std::sort(nodes.begin(),nodes.end(),[](const nlohmann::json & a,const nlohmann::json & b) {
      return a.at("id").get<int>() < b.at("id").get<int>();
    });
    const auto origin=nodes.empty()?std::string("empty"):
      std::to_string(nodes[0]["id"].get<int>())+":"+std::to_string(nodes[0]["stamp_ns"].get<int64_t>());
    if(origin!=origin_) {
      if(!origin_.empty() && origin_!="empty") {++epoch_;}
      origin_=origin;
    }
    return {{"frame_id",map_frame_},{"epoch",instance_+":"+std::to_string(epoch_)},
      {"revision",++revision_},{"stamp_ns",now().nanoseconds()},{"finalized",finalized},{"nodes",nodes}};
  }
  void publish(const nlohmann::json & graph)
  {std_msgs::msg::String msg;msg.data=graph.dump();graph_pub_->publish(msg);}

public:
  explicit DistributedSlam(const rclcpp::NodeOptions & options):DecentralizedMultiRobotSlamToolbox(options)
  {
    alignment_sub_=create_subscription<geometry_msgs::msg::TransformStamped>("slam/map_alignment",rclcpp::QoS(1).transient_local(),
      [this](geometry_msgs::msg::TransformStamped::ConstSharedPtr msg) {
        tf2::fromMsg(msg->transform,public_from_local_);aligned_=true;
      });
    peer_queue_size_=static_cast<size_t>(declare_parameter<int>("peer_scan_queue_size",50));
    if(peer_queue_size_==0 || peer_queue_size_>10000) throw std::invalid_argument("Invalid peer scan queue size");
    alignment_timer_=create_wall_timer(std::chrono::milliseconds(50),[this] {
      if(get_current_state().id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        const auto prior=priors_.value(host_ns_,nlohmann::json::array({0.,0.,0.}));
        geometry_msgs::msg::TransformStamped origin;origin.header.stamp=now();
        origin.header.frame_id=odom_frame_;origin.child_frame_id=host_ns_+"/odom";
        origin.transform.translation.x=prior[0];origin.transform.translation.y=prior[1];
        origin.transform.rotation.z=std::sin(double(prior[2])/2);origin.transform.rotation.w=std::cos(double(prior[2])/2);
        geometry_msgs::msg::TransformStamped correction;
        correction.header.stamp=origin.header.stamp;correction.header.frame_id=map_frame_;correction.child_frame_id=odom_frame_;
        {boost::mutex::scoped_lock lock(map_to_odom_mutex_);correction.transform=tf2::toMsg(map_to_odom_);}
        tfB_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{correction,origin});
      }
      if(!finalized_ && get_current_state().id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE && smapper_) {
        while(!pending_peers_.empty()) {auto scan=pending_peers_.front();pending_peers_.pop_front();acceptPeer(scan);}
      }
      if(!aligned_ || get_current_state().id()!=lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) return;
      geometry_msgs::msg::TransformStamped msg;msg.header.stamp=now();
      msg.header.frame_id="map";msg.child_frame_id=map_frame_;
      msg.transform=tf2::toMsg(public_from_local_);tfB_->sendTransform(msg);
    });
    export_=create_service<std_srvs::srv::Trigger>("slam_toolbox/export_graph",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response) {
        if(!finalized_) {response->message="Finalize before exporting graph";return;}
        const auto path=declare_parameter_if_missing("graph_export_path","/tmp/edgeai-"+host_ns_+"-graph");
        auto request=std::make_shared<slam_toolbox::srv::SerializePoseGraph::Request>();request->filename=path;
        auto result=std::make_shared<slam_toolbox::srv::SerializePoseGraph::Response>();
        serializePoseGraphCallback(nullptr,request,result);
        if(result->result!=slam_toolbox::srv::SerializePoseGraph::Response::RESULT_SUCCESS) {response->message="Graph serialization failed";return;}
        nlohmann::json files={{"encoding","zlib+base64"}};
        for(const auto & ext:{".posegraph",".data"}) {
          std::ifstream file(path+ext,std::ios::binary);
          if(!file) {response->message="Graph file missing";return;}
          const std::string raw(std::istreambuf_iterator<char>(file),{});
          uLongf compressed_size=compressBound(raw.size());
          std::string bytes(compressed_size,'\0');
          if(compress2(reinterpret_cast<Bytef*>(bytes.data()),&compressed_size,
              reinterpret_cast<const Bytef*>(raw.data()),raw.size(),Z_BEST_SPEED)!=Z_OK) {
            response->message="Graph compression failed";return;
          }
          bytes.resize(compressed_size);
          using Encoder=boost::archive::iterators::base64_from_binary<
            boost::archive::iterators::transform_width<std::string::const_iterator,6,8>>;
          std::string encoded(Encoder(bytes.begin()),Encoder(bytes.end()));
          encoded.append((3-bytes.size()%3)%3,'=');
          files[ext]=std::move(encoded);
          std::remove((path+ext).c_str());
        }
        response->success=true;response->message=files.dump();
      });
    priors_=nlohmann::json::parse(declare_parameter<std::string>("initial_priors_json","{}"));
    // Replace the upstream subscription so finalize stops BOTH local and peer scans.
    localized_scan_sub_=create_subscription<edgeai_mapping_msgs::msg::LocalizedLaserScan>(
      get_parameter("scan_subscribe_topic").as_string(),rclcpp::QoS(50),
      [this](edgeai_mapping_msgs::msg::LocalizedLaserScan::ConstSharedPtr scan) {
        if(finalized_) return;
        if(get_current_state().id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE && smapper_) acceptPeer(scan);
        else {if(pending_peers_.size()>=peer_queue_size_) pending_peers_.pop_front();pending_peers_.push_back(scan);}
      });
    graph_pub_=create_publisher<std_msgs::msg::String>("slam_toolbox/anchor_graph",rclcpp::QoS(1).transient_local());
    const double period=declare_parameter<double>("anchor_graph_publish_period_s",.5);
    if(!std::isfinite(period) || period<=0.) {throw std::invalid_argument("Invalid anchor graph publish period");}
    timer_=create_wall_timer(std::chrono::duration<double>(period),[this] {
      if(get_current_state().id()==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE && smapper_) {
        publish(snapshot(finalized_));
      }
    });
    finalize_=create_service<std_srvs::srv::Trigger>("slam_toolbox/finalize_anchors",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response) {
        if(get_current_state().id()!=lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE || !smapper_) {
          response->message="SLAM is not active";return;
        }
        // Same executor as laserCallback: pause before the last map raster and
        // graph snapshot. No further scan can change the handover geometry.
        state_.set(toolbox_types::NEW_MEASUREMENTS,true);
        set_parameter(rclcpp::Parameter("paused_new_measurements",true));
        if(!updateMap()) {response->message="Final map unavailable";return;}
        finalized_=true;auto graph=snapshot(true);publish(graph);
        response->success=!graph["nodes"].empty();response->message=graph.dump();
      });
  }
};

int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);auto node=std::make_shared<DistributedSlam>(rclcpp::NodeOptions());
  rclcpp::spin(node->get_node_base_interface());rclcpp::shutdown();return 0;
}
