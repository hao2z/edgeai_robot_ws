#pragma once
#include <cmath>
#include <optional>

namespace edgeai_navigation
{
// Ages use ROS time; the bounded interruption window uses monotonic time.
struct RecoveryTfTiming
{
  double max_age = 2.0;
  double future_tolerance = 0.5;
  double wait_timeout = 3.0;
  std::optional<double> missing_since;

  bool fresh(double age) const
  {return std::isfinite(age) && age >= -future_tolerance && age <= max_age;}

  bool expired(double monotonic_now)
  {
    if (!missing_since) {missing_since = monotonic_now;}
    return monotonic_now - *missing_since >= wait_timeout;
  }
  void reset() {missing_since.reset();}
};
}
