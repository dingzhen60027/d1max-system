#pragma once
#include <bspline_opt/whole_spline_collision.hpp>
#include <plan_env/solve_budget.hpp>

namespace scan_planner {
// Optimization may destroy an already feasible forward-bend initializer at a
// close rectangular corner. Retain that initializer as a candidate, but ONLY
// after the same native whole-spline check, with the original deadline. The
// normal timing/final validation/adoption pipeline still runs afterwards.
// Never use a failed optimizer iterate, and never change the measured P/V/A.
template<class Query> bool restoreForwardDetourSeed(Eigen::MatrixXd& candidate,
    const Eigen::MatrixXd& seed,double interval,double resolution,
    const SplineHeadingContract& heading,const SolveBudget::Ptr& budget,Query&& occupied) {
  if(!solveAllowed(budget))return false;
  UniformBspline curve(seed,3,interval);
  const auto result=checkWholeSplineCollision(curve,resolution,
    [&](const Eigen::Vector3d& p,double yaw){return solveAllowed(budget)?occupied(p,yaw):1;},
    50000,heading);
  if(result.state!=SplineCollisionState::Clear||!solveAllowed(budget))return false;
  candidate=seed;
  return true;
}
} // namespace scan_planner
