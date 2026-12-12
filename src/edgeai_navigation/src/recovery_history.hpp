#pragma once
#include <cstdint>
#include <optional>
#include "recovery_geometry.hpp"

namespace edgeai_navigation
{
class RecoveryHistory
{
public:
  bool tried(RecoveryPose pose, const RecoveryMotion & motion, double position_radius = .03,
    double angle_radius = .35) const
  {
    for (const auto & item : attempts_) {
      const double yaw = std::atan2(std::sin(pose.yaw - item.pose.yaw), std::cos(pose.yaw - item.pose.yaw));
      if (item.motion.kind == motion.kind && std::abs(item.motion.amount - motion.amount) < .001 &&
        std::hypot(pose.x - item.pose.x, pose.y - item.pose.y) < position_radius && std::abs(yaw) < angle_radius) {return true;}
    }
    return false;
  }
  void add(RecoveryPose pose, RecoveryMotion motion)
  {attempts_.push_back({pose, motion}); if (attempts_.size() > 64) {attempts_.erase(attempts_.begin());}}
  void clear() {attempts_.clear();}
  size_t size() const {return attempts_.size();}
private:
  struct Attempt {RecoveryPose pose; RecoveryMotion motion;};
  std::vector<Attempt> attempts_;
};

// One observation per completed/aborted action. Compare both poses on the SAME map.
// Motion alone is not success: retain a direction only while contact/cost do not worsen.
class AdaptiveRecovery
{
public:
  std::optional<RecoveryPose> pose;
  std::optional<RecoveryMotion> motion;
  bool progress = false;
  unsigned consecutive = 0;

  static int direction(const RecoveryMotion & m)
  {return m.kind == "spin" ? (m.amount > 0 ? 2 : -2) : m.kind == "backup" ? -1 : 1;}

  void observe(RecoveryPose current, double old_contact, double contact,
    double old_preference, double preference, double distance, double angle,
    double contact_tolerance, double cost_tolerance)
  {
    progress = false;
    if (!pose || !motion) {return;}
    const auto & p = *pose;
    const double yaw = std::atan2(std::sin(current.yaw - p.yaw), std::cos(current.yaw - p.yaw));
    const double along = (current.x - p.x) * std::cos(p.yaw) +
      (current.y - p.y) * std::sin(p.yaw);
    const bool moved = motion->kind == "spin" ?
      yaw * (motion->amount > 0 ? 1 : -1) >= angle :
      along * (motion->kind == "backup" ? -1 : 1) >= distance;
    progress = moved && contact <= old_contact + contact_tolerance &&
      preference >= old_preference - cost_tolerance;
  }

  double preference(const RecoveryMotion & candidate, unsigned limit,
    double continuation_bonus, double reverse_penalty) const
  {
    if (!progress || !motion) {return 0.;}
    const int before = direction(*motion), after = direction(candidate);
    if (before == after && consecutive < limit) {return continuation_bonus;}
    return before == -after ? -reverse_penalty : 0.;
  }

  bool continuationLimited(const RecoveryMotion & candidate, unsigned limit) const
  {return progress && motion && direction(*motion) == direction(candidate) && consecutive >= limit;}

  void selected(RecoveryPose start, const RecoveryMotion & candidate)
  {
    consecutive = progress && motion && direction(*motion) == direction(candidate) ? consecutive + 1 : 1;
    pose = start; motion = candidate; progress = false;
  }
  void clear() {*this = AdaptiveRecovery{};}
};

// Counts sustained, measured translation, never just a successful action result.
class TrackingProgress
{
public:
  void failed() {active_ = false;}
  void observe(double now, RecoveryPose pose, bool moving)
  {
    if (!moving) {failed(); return;}
    const bool gap = now < last_time_ || now - last_time_ > .5;
    last_time_ = now;
    if (!active_ || gap) {anchor_ = pose; since_ = now; active_ = true; return;}
    if (now - since_ >= 2.0 && std::hypot(pose.x - anchor_.x, pose.y - anchor_.y) >= .30) {
      ++epoch_; anchor_ = pose; since_ = now;
    }
  }
  uint64_t epoch() const {return epoch_;}
private:
  bool active_ = false;
  double since_ = 0.0;
  double last_time_ = -1.;
  RecoveryPose anchor_{};
  uint64_t epoch_ = 0;
};
}  // namespace edgeai_navigation
