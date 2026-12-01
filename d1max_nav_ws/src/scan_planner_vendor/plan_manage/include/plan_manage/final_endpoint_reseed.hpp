#pragma once
#include <Eigen/Core>
#include <vector>

namespace scan_planner {
// A structural exception to the old .2 m no-hover solve shortcut. The caller
// must have selected the SAME typed final task endpoint with current support
// and endpoint occupancy evidence. This grants only a short SCAN solve, never
// motion: normal A*, optimization, dynamics and whole-curve proof still run.
inline bool finalEndpointShortConnectionAllowed(bool requested,
    const std::vector<Eigen::Vector3d>& reference,const Eigen::Vector3d& actual,
    const Eigen::Vector3d& target,bool planned_splice) {
  if(!requested||planned_splice||reference.size()!=2||!actual.allFinite()||!target.allFinite()||
     !reference.front().allFinite()||!reference.back().allFinite()||
     (reference.front()-actual).norm()>1e-6||(reference.back()-target).norm()>1e-6)return false;
  const double distance=(target-actual).norm();
  return distance>.15&&distance<.2;
}
// Only a literal, measured-start approach to the selected reversal point can
// bypass the no-hover shortcut. A later splice or long loop cannot masquerade
// as a short connector. All ordinary solve and collision checks still apply.
inline bool shortPortalApproachAllowed(bool selected,const std::vector<Eigen::Vector3d>& path,
    const Eigen::Vector3d& actual,const Eigen::Vector3d& target,bool planned_splice) {
  if(!selected||planned_splice||path.size()<2||!actual.allFinite()||!target.allFinite()||
     !path.front().isApprox(actual,1e-9)||!path.back().isApprox(target,1e-9))return false;
  double arc=0.;
  for(std::size_t i=1;i<path.size();++i)arc+=(path[i]-path[i-1]).norm();
  // The projection connector may be lateral to the remaining .2 m of route.
  return (target-actual).norm()>.01&&arc<=.4+1e-9;
}
} // namespace scan_planner
