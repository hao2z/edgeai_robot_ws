#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "slam_toolbox/serialization.hpp"
#include "slam_toolbox/slam_toolbox_localization.hpp"
#include "named_laser.hpp"

namespace edgeai_mapping
{

// Each process localizes one live scanner against a private copy of the frozen graph.
class FleetSlamLocalizer final : public slam_toolbox::LocalizationSlamToolbox
{
public:
  using LocalizationSlamToolbox::LocalizationSlamToolbox;

  void loadPoseGraphByParams() override
  {
    std::string filename;
    geometry_msgs::msg::Pose2D prior;
    bool dock = false;
    if (!shouldStartWithPoseGraph(filename, prior, dock) || dock) {
      throw std::runtime_error("A saved pose graph and an explicit map_start_pose are required");
    }

    auto mapper = std::make_unique<karto::Mapper>();
    auto dataset = std::make_unique<karto::Dataset>();
    if (!serialization::read(filename, *mapper, *dataset, shared_from_this()) ||
      dataset->GetLasers().empty())
    {
      throw std::runtime_error("Cannot load a pose graph with laser measurements: " + filename);
    }

    // Jazzy's loader registers the first stored sensor. All historical scans
    // need their named sensor registered before Karto can match against them.
    const auto & sensors = dataset->GetLasers();
    for (size_t i = 1; i < sensors.size(); ++i) {
      auto * laser = dynamic_cast<karto::LaserRangeFinder *>(sensors[i]);
      if (!laser) {
        throw std::runtime_error("Invalid laser recorded in pose graph: " + filename);
      }
      karto::SensorManager::GetInstance()->RegisterSensor(laser);
    }
    loadSerializedPoseGraph(mapper, dataset);
    process_near_pose_ = std::make_unique<karto::Pose2>(prior.x, prior.y, prior.theta);
    state_.set(toolbox_types::VISUALIZING_GRAPH, true);
  }

protected:
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto status = LocalizationSlamToolbox::on_activate(state);
    // Load the frozen graph through the lifecycle so its sensor registry stays consistent.
    ssDesserialize_.reset();
    ssReset_.reset();
    if (status == CallbackReturn::SUCCESS) {
      // Rescue and peer filtering can join while the last estimate is stationary.
      pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "localization_pose", rclcpp::QoS(1).transient_local());
      pose_pub_->on_activate();
      if (localized_) {
        // Upstream resets this on activation even when resuming the same graph.
        reprocessing_transform_ = map_to_odom_;
      }
    }
    return status;
  }

  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override
  {
    karto::Pose2 odometry;
    if (!pose_helper_->getOdomPose(odometry, scan->header.stamp)) {
      return;
    }
    auto * laser = liveLaser(scan);
    if (!laser) {
      return;
    }
    // Advance TF using fresh sensor stamps only after obtaining a map fix.
    // Karto may skip scans while stationary, but the last correction still applies.
    if (shouldProcessScan(scan, odometry)) {
      auto prior = process_near_pose_ ?
        std::make_unique<karto::Pose2>(*process_near_pose_) : nullptr;
      if (addScan(laser, scan, odometry)) {
        localized_ = true;
      } else if (prior) {
        process_near_pose_ = std::move(prior);
      }
    }
    if (localized_) {
      // The private grid and TF publisher read the header under separate mutexes.
      boost::mutex::scoped_lock mapper_lock(smapper_mutex_);
      boost::mutex::scoped_lock transform_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    localized_ = false;
    scan_header = std_msgs::msg::Header();
    return LocalizationSlamToolbox::on_cleanup(state);
  }

private:
  bool localized_ = false;

  static bool sameCalibration(
    const karto::LaserRangeFinder & a, const karto::LaserRangeFinder & b)
  {
    const auto close = [](double x, double y) {return std::abs(x - y) < 1e-5;};
    const auto pa = a.GetOffsetPose();
    const auto pb = b.GetOffsetPose();
    return close(pa.GetX(), pb.GetX()) && close(pa.GetY(), pb.GetY()) &&
           close(pa.GetHeading(), pb.GetHeading()) &&
           close(a.GetMinimumAngle(), b.GetMinimumAngle()) &&
           close(a.GetMaximumAngle(), b.GetMaximumAngle()) &&
           close(a.GetAngularResolution(), b.GetAngularResolution()) &&
           close(a.GetMinimumRange(), b.GetMinimumRange()) &&
           close(a.GetMaximumRange(), b.GetMaximumRange()) &&
           a.GetIs360Laser() == b.GetIs360Laser();
  }

  karto::LaserRangeFinder * liveLaser(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
  {
    const auto & frame = scan->header.frame_id;
    if (const auto found = lasers_.find(frame); found != lasers_.end()) {
      return found->second.getLaser();
    }
    try {
      auto metadata = laser_assistant_->toLaserMetadata(*scan);
      std::unique_ptr<karto::LaserRangeFinder> calibrated(metadata.getLaser());
      karto::LaserRangeFinder * compatible = nullptr;
      for (auto * sensor : dataset_->GetLasers()) {
        auto * laser = dynamic_cast<karto::LaserRangeFinder *>(sensor);
        if (!laser) {
          continue;
        }
        const auto name = sensor->GetName().ToString();
        if (name == frame || name == "/" + frame) {
          lasers_.emplace(frame, laser_utils::LaserMetadata(laser, metadata.isInverted()));
          return laser;
        }
        if (sameCalibration(*laser, *calibrated)) {
          compatible = laser;
        }
      }
      if (compatible) {
        lasers_.emplace(frame, laser_utils::LaserMetadata(compatible, metadata.isInverted()));
        return compatible;
      }
      // A late-joining robot gets its own model without replacing a historical scanner.
      auto laser = namedLaser(*calibrated, frame);
      auto * live = laser.get();
      {
        boost::mutex::scoped_lock lock(smapper_mutex_);
        dataset_->Add(live);
        laser.release();
        // ProcessAgainstNodesNearBy may add this sensor's first scan without
        // calling GetLastScan, which normally creates the per-sensor buffer.
        smapper_->getMapper()->GetMapperSensorManager()->RegisterSensor(live->GetName());
      }
      lasers_.emplace(frame, laser_utils::LaserMetadata(live, metadata.isInverted()));
      return live;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(get_logger(), "Missing live scanner transform: %s", ex.what());
      return nullptr;
    }
  }
};

}  // namespace edgeai_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<edgeai_mapping::FleetSlamLocalizer>(rclcpp::NodeOptions());
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
