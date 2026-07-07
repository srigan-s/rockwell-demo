#pragma once

#include <cmath>

namespace docking_controller
{

struct DockingTolerance
{
  double position_m{0.05};
  double yaw_rad{0.04};
};

inline bool within_tolerance(
  const double position_error,
  const double yaw_error,
  const DockingTolerance & tolerance)
{
  return std::abs(position_error) <= tolerance.position_m &&
         std::abs(yaw_error) <= tolerance.yaw_rad;
}

}  // namespace docking_controller

