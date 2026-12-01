#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <optional>

#include <bspline_opt/spline_heading_contract.hpp>
#include <plan_manage/forward_motion_boundary.hpp>
#include <plan_env/grid_map.h>
#include <plan_env/solve_budget.hpp>

namespace scan_planner {

// State of the turn a stationary path-tangent curve would request. Use the
// same sweep and attitude model as its final spline, retaining the first native
// non-free status and the original absolute solve budget.
inline int stationaryReferenceTurnOccupancy(GridMap& map,const Eigen::Vector3d& position,
    double measured_yaw,double bearing,double body_extent,const SolveBudget::Ptr& budget) {
  int state=2;
  const bool clear=headingTransitionFree(position,position,measured_yaw,bearing,
      map.getResolution(),body_extent,[&](const Eigen::Vector3d& p,double yaw) {
        state=solveAllowed(budget)?map.getPlanningInflateOccupancy(p,yaw):-1;
        return state==0;
      });
  return clear?0:state;
}

struct MeasuredHeadingStart {
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  double route_yaw{0.};
  double residual_mps{0.};
};

// Near rest, align-then-forward first turns the body in place to the new
// curve's direction. When that in-place turn toward the route is blocked but
// the measured pose itself is clear, start along the measured body heading
// instead: the curve leaves forward and bends toward the route, and the
// unchanged whole-curve query still certifies every pose and rotation. The
// seed speed stays inside the measured-join tolerance, so adoption still
// compares the literal acquired state. This only selects an optimizer
// boundary: occupancy, the measured pose and the route are never changed.
// free(position,yaw) is the native planning query: true only when clear.
template<class Free>
std::optional<MeasuredHeadingStart> measuredHeadingStart(const ForwardMotionBoundary& boundary,
    const Eigen::Vector3d& position,const Eigen::Vector3d& measured_velocity,double measured_yaw,
    double minimum_direction_speed,double resolution,double body_extent,Free free) {
  if(!position.allFinite()||!measured_velocity.allFinite()||!boundary.velocity.allFinite()||
     !boundary.reference_direction.allFinite()||!std::isfinite(measured_yaw)||
     !(minimum_direction_speed>0.)||!(resolution>0.)||!(body_extent>0.))return {};
  // Only a start that would otherwise begin with an in-place alignment turn.
  if(boundary.velocity.head<2>().norm()>=minimum_direction_speed)return {};
  const Eigen::Vector2d route=boundary.reference_direction.head<2>();
  if(!(route.norm()>1e-6))return {};
  const Eigen::Vector2d heading{std::cos(measured_yaw),std::sin(measured_yaw)};
  const double cosine=heading.dot(route.normalized());
  // Route behind the body: driving forward would only lead away from it.
  if(!(cosine>0.))return {};
  const double route_yaw=std::atan2(route.y(),route.x());
  if(!free(position,measured_yaw))return {};  // The body itself is blocked.
  if(headingTransitionFree(position,position,measured_yaw,route_yaw,resolution,body_extent,free))
    return {};  // Turning in place is clear: keep the align-then-forward start.
  const double speed=std::clamp(measured_velocity.head<2>().dot(heading),
      1.25*minimum_direction_speed,2.*minimum_direction_speed);
  // Follow the route grade projected on the heading, so stairs keep their slope.
  const Eigen::Vector3d velocity(speed*heading.x(),speed*heading.y(),
      speed*cosine*boundary.reference_direction.z()/route.norm());
  const double residual=(velocity-measured_velocity).norm();
  if(!(residual<=.8*measured_candidate_join_velocity_tolerance_mps))return {};
  return MeasuredHeadingStart{velocity,route_yaw,residual};
}

} // namespace scan_planner
