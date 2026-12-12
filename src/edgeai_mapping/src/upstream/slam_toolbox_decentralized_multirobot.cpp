/*
 * Decentralized multirobot_slam_toolbox
 * Copyright Work Modifications (c) 2025, Achala Athukorala
 *
 * THE WORK (AS DEFINED BELOW) IS PROVIDED UNDER THE TERMS OF THIS CREATIVE
 * COMMONS PUBLIC LICENSE ("CCPL" OR "LICENSE"). THE WORK IS PROTECTED BY
 * COPYRIGHT AND/OR OTHER APPLICABLE LAW. ANY USE OF THE WORK OTHER THAN AS
 * AUTHORIZED UNDER THIS LICENSE OR COPYRIGHT LAW IS PROHIBITED.
 *
 * BY EXERCISING ANY RIGHTS TO THE WORK PROVIDED HERE, YOU ACCEPT AND AGREE TO
 * BE BOUND BY THE TERMS OF THIS LICENSE. THE LICENSOR GRANTS YOU THE RIGHTS
 * CONTAINED HERE IN CONSIDERATION OF YOUR ACCEPTANCE OF SUCH TERMS AND
 * CONDITIONS.
 *
 */

#include "slam_toolbox_decentralized_multirobot.hpp"
#include <limits>

namespace slam_toolbox
{

/*****************************************************************************/
DecentralizedMultiRobotSlamToolbox::DecentralizedMultiRobotSlamToolbox(rclcpp::NodeOptions options)
: SlamToolbox(options)
/*****************************************************************************/
{
  /** For decentralized multi-robot slam, each robot runs a slam_toolbox instance
   *  Each slam_toolbox instace should be run with a unique namespace
   *  This namespace acts as the 'identity' of the particular slam_toolbox instance
   */
  host_ns_ = this->get_namespace();
  // Remove namespace leading slash
  if (!host_ns_.empty() && host_ns_.front() == '/') host_ns_.erase(0,1);
  if (host_ns_.empty()) {
    RCLCPP_ERROR(get_logger(), "This node must run in a non-root namespace (e.g., /robot1).");
    throw std::runtime_error("Namespace required");
  }

  if (!this->has_parameter("scan_share_topic")) {
    this->declare_parameter("scan_share_topic", "/localized_scan");
  }
  localized_scan_topic_ = this->get_parameter("scan_share_topic").as_string();
  RCLCPP_INFO(get_logger(), "Sharing scans on:  %s topic", localized_scan_topic_.c_str());

  declare_parameter<std::string>("scan_publish_topic", localized_scan_topic_);
  declare_parameter<std::string>("scan_subscribe_topic", localized_scan_topic_);
  localized_scan_pub_ = this->create_publisher<edgeai_mapping_msgs::msg::LocalizedLaserScan>(
    get_parameter("scan_publish_topic").as_string(), rclcpp::QoS(50).transient_local());
  localized_scan_sub_ = this->create_subscription<edgeai_mapping_msgs::msg::LocalizedLaserScan>(
    get_parameter("scan_subscribe_topic").as_string(), 10, std::bind(
      &DecentralizedMultiRobotSlamToolbox::localizedScanCallback,
      this, std::placeholders::_1));
}

/*****************************************************************************/
void DecentralizedMultiRobotSlamToolbox::laserCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
/*****************************************************************************/
{
  // store scan header
  {
    boost::mutex::scoped_lock lock(map_to_odom_mutex_);
    scan_header = scan->header;
  }
  // no odom info
  Pose2 pose;
  if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
    RCLCPP_WARN(get_logger(), "Failed to compute odom pose");
    return;
  }

  // ensure the laser can be used
  LaserRangeFinder * laser = getLaser(scan);

  if (!laser) {
    RCLCPP_WARN(
      get_logger(), "Failed to create laser device for"
      " %s; discarding scan", scan->header.frame_id.c_str());
    return;
  }

  // Note: When paused, only host scan processing will be paused.
  // Scan data from peers will still be processed -> refer to localizedScanCallback
  if (shouldProcessScan(scan, pose)) {
    LocalizedRangeScan * range_scan = addScan(laser, scan, pose);
    if (range_scan != nullptr) {
      Matrix3 covariance;
      covariance.SetToIdentity();
      publishLocalizedScan(
        scan, laser->GetOffsetPose(),
        range_scan->GetOdometricPose(), covariance, scan->header.stamp);
    }
  }
}

/*****************************************************************************/
void DecentralizedMultiRobotSlamToolbox::localizedScanCallback(
  edgeai_mapping_msgs::msg::LocalizedLaserScan::ConstSharedPtr localized_scan)
{
  std::string scan_ns = localized_scan->scan.header.frame_id.substr(
    0, localized_scan->scan.header.frame_id.find('/'));
  if (scan_ns == host_ns_) {
    return;  // Ignore callbacks from ourself
  }

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan =
    std::make_shared<sensor_msgs::msg::LaserScan>(localized_scan->scan);
  tf2::Quaternion quat_tf;
  tf2::convert(localized_scan->pose.pose.pose.orientation, quat_tf);
  Pose2 pose(localized_scan->pose.pose.pose.position.x,
    localized_scan->pose.pose.pose.position.y,
    tf2::getYaw(quat_tf));

  LaserRangeFinder * laser = getLaser(localized_scan);
  if (!laser) {
    RCLCPP_WARN(
      get_logger(), "Failed to create device for received localizedScanner"
      " %s; discarding scan", scan->header.frame_id.c_str());
    return;
  }
  LocalizedRangeScan * range_scan = addExternalScan(laser, scan, pose);

  if (range_scan != nullptr) {
    // Peer pose is exported in the graph snapshot, never as a competing base TF.
    (void)range_scan;
  }
}

/*****************************************************************************/
LocalizedRangeScan * DecentralizedMultiRobotSlamToolbox::addExternalScan(
  LaserRangeFinder * laser,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  // get our localized range scan
  LocalizedRangeScan * range_scan = getLocalizedRangeScan(
    laser, scan, odom_pose);

  // Add the localized range scan to the smapper
  boost::mutex::scoped_lock lock(smapper_mutex_);
  bool processed = false, update_reprocessing_transform = false;

  Matrix3 covariance;
  covariance.SetToIdentity();

  if (processor_type_ == PROCESS) {
    processed = smapper_->getMapper()->Process(range_scan, &covariance);
  } else if (processor_type_ == PROCESS_FIRST_NODE) {
    processed = smapper_->getMapper()->ProcessAtDock(range_scan, &covariance);
    processor_type_ = PROCESS;
    update_reprocessing_transform = true;
  } else if (processor_type_ == PROCESS_NEAR_REGION) {
    boost::mutex::scoped_lock l(pose_mutex_);
    if (!process_near_pose_) {
      RCLCPP_ERROR(
        get_logger(), "Process near region called without a "
        "valid region request. Ignoring scan.");
      return nullptr;
    }
    range_scan->SetOdometricPose(*process_near_pose_);
    range_scan->SetCorrectedPose(range_scan->GetOdometricPose());
    process_near_pose_.reset(nullptr);
    processed = smapper_->getMapper()->ProcessAgainstNodesNearBy(
      range_scan, false, &covariance);
    update_reprocessing_transform = true;
    processor_type_ = PROCESS;
  } else {
    RCLCPP_FATAL(
      get_logger(), "SlamToolbox: No valid processor type set! Exiting.");
    exit(-1);
  }

  // if successfully processed, create odom to map transformation
  // and add our scan to storage
  if (processed) {
    dataset_->Add(range_scan);
    if (enable_interactive_mode_) {
      scan_holder_->addScan(*scan);
    }
  } else {
    delete range_scan;
    range_scan = nullptr;
  }

  return range_scan;
}

/*****************************************************************************/
LaserRangeFinder * DecentralizedMultiRobotSlamToolbox::getLaser(
  const edgeai_mapping_msgs::msg::LocalizedLaserScan::ConstSharedPtr localized_scan)
/*****************************************************************************/
{
  const std::string & frame = localized_scan->scan.header.frame_id;
  if (lasers_.find(frame) == lasers_.end()) {
    try {
      const auto & scan = localized_scan->scan;
      const auto & mount = localized_scan->scanner_offset.transform;
      auto * laser = LaserRangeFinder::CreateLaserRangeFinder(
        karto::LaserRangeFinder_Custom, karto::Name(frame));
      laser->SetOffsetPose(Pose2(mount.translation.x, mount.translation.y, tf2::getYaw(mount.rotation)));
      laser->SetMinimumRange(scan.range_min); laser->SetMaximumRange(scan.range_max);
      laser->SetMinimumAngle(scan.angle_min); laser->SetMaximumAngle(scan.angle_max);
      laser->SetAngularResolution(scan.angle_increment);
      if (!has_parameter("max_laser_range")) declare_parameter<double>("max_laser_range",25.);
      laser->SetRangeThreshold(std::min(get_parameter("max_laser_range").as_double(), double(scan.range_max)));
      // Match the installed LaserAssistant: an inclusive 360-degree endpoint
      // must not lose a beam when Karto computes the expected reading count.
      const double angular_range=std::abs(scan.angle_max-scan.angle_min);
      bool full_circle=std::abs(angular_range-2*M_PI)<scan.angle_increment-2*std::numeric_limits<float>::epsilon()*M_PI;
      if(angular_range>6.10865 && std::round(angular_range/scan.angle_increment)+1==scan.ranges.size()) full_circle=false;
      laser->SetIs360Laser(full_circle);
      tf2::Quaternion q; tf2::fromMsg(mount.rotation, q);
      const bool inverted = tf2::Matrix3x3(q).getColumn(2).z() <= 0.;
      lasers_.emplace(frame, laser_utils::LaserMetadata(laser, inverted));
      dataset_->Add(laser, true);
    } catch (tf2::TransformException & e) {
      RCLCPP_ERROR(
        get_logger(), "Failed to compute laser pose[%s], "
        "aborting initialization (%s)", frame.c_str(), e.what());
      return nullptr;
    }
  }

  return lasers_[frame].getLaser();
}

/*****************************************************************************/
void DecentralizedMultiRobotSlamToolbox::publishLocalizedScan(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  const Pose2 & offset,
  const Pose2 & pose,
  const Matrix3 & cov,
  const rclcpp::Time & t)
/*****************************************************************************/
{
  edgeai_mapping_msgs::msg::LocalizedLaserScan scan_msg;

  scan_msg.scan = *scan;

  tf2::Quaternion q_offset(0., 0., 0., 1.0);
  q_offset.setRPY(0., 0., offset.GetHeading());
  tf2::Transform scanner_offset(q_offset, tf2::Vector3(offset.GetX(), offset.GetY(), 0.0));
  tf2::toMsg(scanner_offset, scan_msg.scanner_offset.transform);
  scan_msg.scanner_offset.header.stamp = t;

  tf2::Quaternion q(0., 0., 0., 1.0);
  q.setRPY(0., 0., pose.GetHeading());
  tf2::Transform transform(q, tf2::Vector3(pose.GetX(), pose.GetY(), 0.0));
  tf2::toMsg(transform, scan_msg.pose.pose.pose);

  scan_msg.pose.pose.covariance[0] = cov(0, 0) * position_covariance_scale_;  // x
  scan_msg.pose.pose.covariance[1] = cov(0, 1) * position_covariance_scale_;  // xy
  scan_msg.pose.pose.covariance[6] = cov(1, 0) * position_covariance_scale_;  // xy
  scan_msg.pose.pose.covariance[7] = cov(1, 1) * position_covariance_scale_;  // y
  scan_msg.pose.pose.covariance[35] = cov(2, 2) * yaw_covariance_scale_;      // yaw
  scan_msg.pose.header.stamp = t;

  // Application TF frames may already carry the producer namespace.
  const auto owned=[this](std::string frame) {
    if (!frame.empty() && frame.front()=='/') frame.erase(0,1);
    return frame.rfind(host_ns_+"/",0)==0 ? frame : host_ns_+"/"+frame;
  };
  scan_msg.scan.header.frame_id=owned(scan->header.frame_id);
  scan_msg.pose.header.frame_id=owned(map_frame_);
  scan_msg.scanner_offset.child_frame_id=scan_msg.scan.header.frame_id;
  scan_msg.scanner_offset.header.frame_id=owned(base_frame_);

  localized_scan_pub_->publish(scan_msg);
}

/*****************************************************************************/
bool DecentralizedMultiRobotSlamToolbox::deserializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp)
/*****************************************************************************/
{
  if (req->match_type == procType::LOCALIZE_AT_POSE) {
    RCLCPP_WARN(
      get_logger(), "Requested a localization deserialization "
      "in non-localization mode.");
    return false;
  }

  return SlamToolbox::deserializePoseGraphCallback(request_header, req, resp);
}

}  // namespace slam_toolbox
