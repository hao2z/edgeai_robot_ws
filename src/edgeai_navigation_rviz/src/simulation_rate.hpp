#pragma once
#include <cmath>
#include <deque>
#include <optional>
#include <utility>

namespace edgeai_navigation_rviz
{
// Called at 1 Hz with the RViz node's existing ROS clock and a steady wall clock.
class SimulationRate
{
public:
  std::optional<double> sample(double wall, double sim)
  {
    if (!std::isfinite(wall) || !std::isfinite(sim) || sim <= 0.) {
      samples_.clear(); return std::nullopt;
    }
    if (!samples_.empty() && (wall <= samples_.back().first || sim < samples_.back().second)) {
      samples_.clear();  // Simulation reset or clock change starts a new window.
    }
    samples_.emplace_back(wall, sim);
    while (samples_.size() > 2 && samples_[1].first <= wall-10.) {samples_.pop_front();}
    const double elapsed = wall-samples_.front().first;
    if (elapsed <= 0.) {return std::nullopt;}
    return (sim-samples_.front().second)/elapsed;
  }
private:
  std::deque<std::pair<double, double>> samples_;
};
}  // namespace edgeai_navigation_rviz
