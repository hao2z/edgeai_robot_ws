#pragma once

#include <memory>
#include "slam_toolbox/laser_utils.hpp"

namespace edgeai_mapping
{

// Karto sensor names are immutable. Copy the calibrated model under the scan's name.
inline std::unique_ptr<karto::LaserRangeFinder> namedLaser(
  const karto::LaserRangeFinder & calibrated, const std::string & name)
{
  auto laser = std::unique_ptr<karto::LaserRangeFinder>(
    karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, karto::Name(name)));
  laser->SetOffsetPose(calibrated.GetOffsetPose());
  laser->SetMinimumRange(calibrated.GetMinimumRange());
  laser->SetMaximumRange(calibrated.GetMaximumRange());
  laser->SetMinimumAngle(calibrated.GetMinimumAngle());
  laser->SetMaximumAngle(calibrated.GetMaximumAngle());
  laser->SetAngularResolution(calibrated.GetAngularResolution());
  laser->SetRangeThreshold(calibrated.GetRangeThreshold());
  laser->SetIs360Laser(calibrated.GetIs360Laser());
  return laser;
}

}  // namespace edgeai_mapping
