#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "peer_raster.hpp"

namespace edgeai_navigation
{
class PeerFootprintLayer : public nav2_costmap_2d::Layer
{
  using Pose = geometry_msgs::msg::PoseStamped;
  using Path = nav_msgs::msg::Path;
  struct Body {double x, y, c, s, reach;};
  struct RoutePoint {double x, y, weight;};

public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("pose_topic", rclcpp::ParameterValue(std::string("peer_pose")));
    declareParameter("bounds", rclcpp::ParameterValue(std::vector<double>{-.3125, .1125, -.165, .165}));
    declareParameter("padding_m", rclcpp::ParameterValue(.03));
    declareParameter("max_age_s", rclcpp::ParameterValue(.5));
    declareParameter("body_range_m", rclcpp::ParameterValue(0.0));
    declareParameter("path_topic", rclcpp::ParameterValue(std::string("")));
    declareParameter("path_length_m", rclcpp::ParameterValue(2.0));
    declareParameter("path_radius_m", rclcpp::ParameterValue(.25));
    declareParameter("path_cost", rclcpp::ParameterValue(0));
    std::string topic, path_topic;
    node->get_parameter(getFullName("pose_topic"), topic);
    node->get_parameter(getFullName("bounds"), bounds_);
    node->get_parameter(getFullName("padding_m"), padding_);
    node->get_parameter(getFullName("max_age_s"), max_age_);
    node->get_parameter(getFullName("body_range_m"), body_range_);
    node->get_parameter(getFullName("path_topic"), path_topic);
    node->get_parameter(getFullName("path_length_m"), path_length_);
    node->get_parameter(getFullName("path_radius_m"), path_radius_);
    node->get_parameter(getFullName("path_cost"), path_cost_);
    if (bounds_.size() != 4 ||
      !std::all_of(bounds_.begin(), bounds_.end(), [](double v) {return std::isfinite(v);}) ||
      bounds_[0] >= bounds_[1] || bounds_[2] >= bounds_[3] ||
      !std::isfinite(padding_) || padding_ < 0 || !std::isfinite(max_age_) || max_age_ <= 0 ||
      !std::isfinite(body_range_) || body_range_ < 0 ||
      !std::isfinite(path_length_) || path_length_ <= 0 ||
      !std::isfinite(path_radius_) || path_radius_ <= 0 || path_cost_ < 0 ||
      path_cost_ >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
      throw std::runtime_error("Invalid peer footprint layer parameters");
    }
    reach_ = std::hypot(std::max(std::abs(bounds_[0]), std::abs(bounds_[1])) + padding_,
      std::max(std::abs(bounds_[2]), std::abs(bounds_[3])) + padding_);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    sub_ = node->create_subscription<Pose>(topic, rclcpp::QoS(1),
      [this](Pose::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = msg;
      }, options);
    if (!path_topic.empty() && path_cost_ > 0) {
      path_sub_ = node->create_subscription<Path>(path_topic, rclcpp::QoS(1),
        [this](Path::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          latest_path_ = msg;
        }, options);
    }
    current_ = enabled_ = true;
  }

  void updateBounds(double robot_x, double robot_y, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    const auto include = [&](double x, double y, double radius) {
        *min_x = std::min(*min_x, x - radius);
        *min_y = std::min(*min_y, y - radius);
        *max_x = std::max(*max_x, x + radius);
        *max_y = std::max(*max_y, y + radius);
      };
    // Reset the old region through the layered map, preserving static/scan costs.
    if (body_) {include(body_->x, body_->y, body_->reach);}
    for (const auto & p : route_) {include(p.x, p.y, path_radius_);}
    body_.reset();
    route_.clear();
    Pose::ConstSharedPtr msg;
    Path::ConstSharedPtr path;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      msg = latest_;
      path = latest_path_;
    }
    if (!msg || msg->header.frame_id.empty()) {return;}
    const auto age = (clock_->now() - rclcpp::Time(msg->header.stamp, clock_->get_clock_type())).seconds();
    if (age < -.05 || age > max_age_) {return;}
    Pose pose = *msg;
    try {
      const auto & frame = layered_costmap_->getGlobalFrameID();
      if (frame != pose.header.frame_id) {pose = tf_->transform(pose, frame);}
    } catch (const tf2::TransformException &) {return;}
    const double x = pose.pose.position.x, y = pose.pose.position.y, yaw = tf2::getYaw(pose.pose.orientation);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {return;}
    const double resolution = layered_costmap_->getCostmap()->getResolution();
    if (body_range_ == 0 || std::hypot(x - robot_x, y - robot_y) <= body_range_) {
      body_ = Body{x, y, std::cos(yaw), std::sin(yaw), reach_ + resolution};
      include(x, y, body_->reach);
    }
    if (path && path->header.frame_id == pose.header.frame_id) {
      // The publisher refreshes the active path once per second, and clears it on finish.
      const auto path_age = (clock_->now() -
        rclcpp::Time(path->header.stamp, clock_->get_clock_type())).seconds();
      if (path_age >= -.05 && path_age <= 3.) {
        sampleRoute(*path, x, y, resolution);
        for (const auto & p : route_) {include(p.x, p.y, path_radius_);}
      }
    }
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j,
    int max_i, int max_j) override
  {
    for (const auto & p : route_) {
      int x0, y0, x1, y1;
      grid.worldToMapEnforceBounds(p.x - path_radius_, p.y - path_radius_, x0, y0);
      grid.worldToMapEnforceBounds(p.x + path_radius_, p.y + path_radius_, x1, y1);
      for (int y = std::max(y0, min_j); y < std::min(y1 + 1, max_j); ++y) {
        for (int x = std::max(x0, min_i); x < std::min(x1 + 1, max_i); ++x) {
          const auto old = grid.getCost(x, y);
          if (old == nav2_costmap_2d::NO_INFORMATION || old >= path_cost_ * p.weight) {continue;}
          double wx, wy;
          grid.mapToWorld(x, y, wx, wy);
          const double lateral = std::hypot(wx - p.x, wy - p.y);
          if (lateral < path_radius_) {
            const auto cost = static_cast<unsigned char>(
              path_cost_ * p.weight * (1. - lateral / path_radius_));
            if (cost > old) {grid.setCost(x, y, cost);}
          }
        }
      }
    }
    if (!body_) {return;}
    const auto & b = *body_;
    int x0, y0, x1, y1;
    grid.worldToMapEnforceBounds(b.x - b.reach, b.y - b.reach, x0, y0);
    grid.worldToMapEnforceBounds(b.x + b.reach, b.y + b.reach, x1, y1);
    for (int y = std::max(y0, min_j); y < std::min(y1 + 1, max_j); ++y) {
      for (int x = std::max(x0, min_i); x < std::min(x1 + 1, max_i); ++x) {
        double wx, wy;
        grid.mapToWorld(x, y, wx, wy);
        const double dx = wx - b.x, dy = wy - b.y;
        if (peerCellIntersects(dx, dy, b.c, b.s, bounds_[0], bounds_[1],
          bounds_[2], bounds_[3], padding_, grid.getResolution()))
        {
          grid.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }

  void reset() override {current_ = true;}
  bool isClearable() override {return false;}

private:
  void sampleRoute(const Path & path, double x, double y, double resolution)
  {
    // Project the peer onto its path so already traversed segments carry no cost.
    double best = std::numeric_limits<double>::infinity(), fraction = 0;
    std::size_t first = 0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length2 = dx * dx + dy * dy;
      if (!std::isfinite(length2)) {return;}
      if (length2 < 1e-10) {continue;}
      const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0., 1.);
      const double d = std::hypot(a.x + t * dx - x, a.y + t * dy - y);
      if (d < best) {best = d; first = i; fraction = t;}
    }
    if (!first || best > .5) {return;}
    double traveled = 0, next_sample = 0;
    for (std::size_t i = first; i < path.poses.size() && next_sample < path_length_; ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length = std::hypot(dx, dy);
      if (length < 1e-5) {continue;}
      const double start = i == first ? fraction : 0.;
      const double end = traveled + length * (1. - start);
      while (next_sample <= end && next_sample < path_length_) {
        const double t = start + (next_sample - traveled) / length;
        route_.push_back({a.x + t * dx, a.y + t * dy, 1. - next_sample / path_length_});
        next_sample += resolution;
      }
      traveled = end;
    }
  }

  std::mutex mutex_;
  Pose::ConstSharedPtr latest_;
  Path::ConstSharedPtr latest_path_;
  rclcpp::Subscription<Pose>::SharedPtr sub_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  std::optional<Body> body_;
  std::vector<RoutePoint> route_;
  std::vector<double> bounds_;
  double padding_, max_age_, reach_;
  double body_range_, path_length_, path_radius_;
  int path_cost_;
};
}  // namespace edgeai_navigation

PLUGINLIB_EXPORT_CLASS(edgeai_navigation::PeerFootprintLayer, nav2_costmap_2d::Layer)
