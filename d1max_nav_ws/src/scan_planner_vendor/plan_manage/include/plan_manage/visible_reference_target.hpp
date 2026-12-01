#pragma once
#include <plan_manage/reference_target.hpp>
#include <bspline_opt/spline_heading_contract.hpp>
#include <plan_manage/motion_sweep.hpp>
#include <plan_manage/planning_support.hpp>
#include <plan_env/solve_budget.hpp>
#include <algorithm>
#include <array>
#include <type_traits>

namespace scan_planner {
struct VisibleReferenceTarget {
  ReferenceTargetResult target;
  std::vector<Eigen::Vector3d> support_path;
  std::size_t candidates{0};
  bool forward_bend{false};
};

namespace side_target_detail {
enum class CollisionPolicy { PlanningGeometry, ObservedEvidence };
inline auto nearestSupport(const MotionSupport& support,double x,double y,double) {
  return support.nearest(x,y);
}
inline auto nearestSupport(const PlanningSupport& support,double x,double y,double z) {
  return support.nearest(x,y,z);
}
inline bool explicitBodyModel(const MotionSupport&) {return false;}
inline bool explicitBodyModel(const PlanningSupport& support) {return support.model()!=nullptr;}
inline std::optional<Eigen::Vector3d> modeledBody(const MotionSupport&,const Eigen::Vector3d&) {return {};}
inline std::optional<Eigen::Vector3d> modeledBody(const PlanningSupport& support,const Eigen::Vector3d& body) {
  return support.bodyPositionOnSupport(body);
}
inline bool supportHeightAllowed(const MotionSupport& support,double dz,double distance) {
  return std::abs(dz)<=support.source.max_support_step_m+
    std::tan(support.source.max_support_slope_rad)*distance;
}
inline bool supportHeightAllowed(const PlanningSupport& support,double dz,double distance) {
  // A stair candidate is covered by literal, XYZ-matched original support
  // samples. The packet's zero legacy flat limits are NOT a level-floor claim
  // or permission to send stair-mode commands. Native collision is unchanged.
  if(const auto* flat=support.flatSupport())return supportHeightAllowed(*flat,dz,distance);
  return support.isStair();
}

// Additional *guidance*, not a new motion gate. A rectangular body can clear
// its rear corner by translating while turning even when an in-place rotation
// is impossible. Quintic Bezier endpoints have the acquired/route tangents and
// zero curvature. Native optimization and whole-curve collision still decide
// whether the resulting B-spline is usable. No holonomic side-slip is assumed.
template<class Query> inline bool forwardSideBend(
    VisibleReferenceTarget& out,const DiscreteReference& route,const Eigen::Vector3d& body,
    double measured_yaw,double progress,double horizon,const MotionSupport& support,
    GridMap& map,const SolveBudget::Ptr& budget,std::size_t query_limit,Query&& collision_free) {
  const Eigen::Vector2d entry(std::cos(measured_yaw),std::sin(measured_yaw));
  const auto origin=route.sample(progress);
  Eigen::Vector2d forward=(route.sample(std::min(route.length(),progress+.2))-origin).head<2>();
  if(forward.norm()<1e-6)return false;
  forward.normalize();const Eigen::Vector2d left(-forward.y(),forward.x());
  const double current_side=(body-origin).head<2>().dot(left);
  const std::array<double,2> sides=current_side<-.1?std::array<double,2>{-1.,1.}:std::array<double,2>{1.,-1.};
  const auto start_ground=support.nearest(body.x(),body.y());
  if(!start_ground)return false;
  double previous_arc=-1.;
  for(double advance:{1.6,1.2,.9}) {
    const double arc=std::min(route.length(),progress+std::min(advance,horizon));
    if(std::abs(arc-previous_arc)<1e-6)continue;
    previous_arc=arc;
    const auto on_route=route.sample(arc);
    Eigen::Vector2d exit=(on_route-route.sample(std::max(progress,arc-.2))).head<2>();
    if(exit.norm()<1e-6)continue;
    exit.normalize();
    for(double side:sides)for(double offset:{.45,.65,.85,1.05,1.25}) {
      if(!solveAllowed(budget)||out.target.queries>=query_limit)return false;
      if(std::abs(current_side)>.2&&side*current_side<0.)continue;
      ++out.candidates;
      const Eigen::Vector2d target=on_route.head<2>()+side*offset*left;
      const Eigen::Vector2d delta=target-body.head<2>();
      // This family is forward-only. Rear goals retain the existing turning
      // strategy; do not construct a cusp and call it a forward connection.
      if(delta.norm()>std::min(2.,horizon)||delta.dot(entry)<=.25||delta.dot(exit)<=.25)continue;
      const auto end_ground=support.nearest(target.x(),target.y());
      if(!end_ground)continue;
      const Eigen::Vector3d goal(target.x(),target.y(),end_ground->z+support.source.body_reference_height_m);
      if(!collision_free(goal,std::atan2(exit.y(),exit.x())))continue;
      // A short forward lead also survives the native cubic fit at rest,
      // whose fixed zero velocity/acceleration otherwise tends to round the
      // first tangent toward the side goal. It is checked geometry, not an
      // unchecked motion command. The body-sized lead is part of this fallback
      // only; successful normal routes and rotate/straight candidates do not
      // change. No reverse or sideways segment is introduced.
      const double lead=std::min(bodyExtent(map.bodyEnvelope())*.6,delta.dot(entry)*.3);
      const Eigen::Vector2d bend_start=body.head<2>()+lead*entry;
      const double handle=(target-bend_start).norm()/5.;
      std::array<Eigen::Vector2d,6> controls{{bend_start,bend_start+handle*entry,
        bend_start+2.*handle*entry,target-2.*handle*exit,target-handle*exit,target}};
      // Convex-hull derivative bound guarantees each parametric step moves
      // <= half a voxel, including near the curve's middle, not just its chord.
      double derivative_bound=0.;
      for(std::size_t j=1;j<controls.size();++j)
        derivative_bound=std::max(derivative_bound,5.*(controls[j]-controls[j-1]).norm());
      const int steps=std::max(2,int(std::ceil(derivative_bound/std::min(.025,map.getResolution()*.5))));
      if(steps>512)continue;
      std::vector<Eigen::Vector3d> path{body};
      Eigen::Vector3d previous=body;double previous_yaw=measured_yaw,previous_z=start_ground->z;
      bool valid=collision_free(body,measured_yaw);
      const int lead_steps=std::max(1,int(std::ceil(lead/std::min(.025,map.getResolution()*.5))));
      for(int i=1;i<=lead_steps+steps&&valid;++i) {
        const double u=std::max(0.,double(i-lead_steps)/steps);
        auto points=controls;
        for(int degree=5;degree>1;--degree)
          for(int j=0;j<degree;++j)points[j]=(1.-u)*points[j]+u*points[j+1];
        const Eigen::Vector2d tangent=i<=lead_steps?entry:Eigen::Vector2d(5.*(points[1]-points[0]));
        const Eigen::Vector2d xy=i<=lead_steps?Eigen::Vector2d(body.head<2>()+entry*(lead*i/lead_steps)):
          Eigen::Vector2d((1.-u)*points[0]+u*points[1]);
        if(tangent.norm()<1e-6){valid=false;break;}
        const auto ground=support.nearest(xy.x(),xy.y());
        if(!ground||!supportHeightAllowed(support,ground->z-previous_z,(xy-previous.head<2>()).norm())||
           !supportHeightAllowed(support,ground->z-start_ground->z,(xy-body.head<2>()).norm())) {
          valid=false;break;
        }
        const Eigen::Vector3d sample(xy.x(),xy.y(),ground->z+support.source.body_reference_height_m);
        const double yaw=std::atan2(tangent.y(),tangent.x());
        // Sample *coupled* translation/yaw, including the corner's rotation
        // travel, instead of checking every yaw at every position. This is a
        // guide only; the unchanged native final spline sweep is authoritative.
        const double turn=std::atan2(std::sin(yaw-previous_yaw),std::cos(yaw-previous_yaw));
        const double travel=(sample-previous).norm()+bodyExtent(map.bodyEnvelope())*std::abs(turn);
        const int subdivisions=std::max(1,int(std::ceil(travel/(map.getResolution()*.5))));
        for(int k=1;k<=subdivisions&&valid;++k) {
          const double fraction=double(k)/subdivisions;
          valid=collision_free(previous+fraction*(sample-previous),previous_yaw+fraction*turn);
        }
        if(valid)path.push_back(sample);
        previous=sample;previous_yaw=yaw;previous_z=ground->z;
      }
      if(!valid)continue;
      out.target.valid=true;out.target.arc=arc;out.target.point=path.back();
      out.target.reason="reference_target_visible_side";out.support_path=std::move(path);
      out.forward_bend=true;return true;
    }
  }
  return false;
}

// Shared source-support and rotation geometry. PlanningGeometry generates a
// candidate, not a FREE certificate or a command braking proof. The strict
// compatibility path keeps its independent observed-evidence checks.
template<class Support> inline VisibleReferenceTarget selectSideTarget(
    const DiscreteReference& route,const Eigen::Vector3d& body,double measured_yaw,
    double progress,double horizon,const Support& support,GridMap& map,const std::string& frame,
    const SolveBudget::Ptr& budget,std::size_t query_limit,CollisionPolicy policy,const BrakingModel* braking,
    BodyHeadingPolicy heading_policy=BodyHeadingPolicy::PathTangent,bool prefer_forward_bend=false) {
  const bool observed_evidence=policy==CollisionPolicy::ObservedEvidence;
  VisibleReferenceTarget out;out.target.reason=observed_evidence ? "waiting_observed_side_target" : "waiting_side_target";
  if(!body.allFinite()||!std::isfinite(measured_yaw)||!std::isfinite(progress)||
     !std::isfinite(horizon)||horizon<=0.||route.length()<=0.||!support.valid||
     frame.empty()||support.source.frame_id!=frame||(observed_evidence&&!map.requiresObservedFree())||
     query_limit<1||query_limit>4096||!solveAllowed(budget)||
     (heading_policy!=BodyHeadingPolicy::PathTangent&&heading_policy!=BodyHeadingPolicy::HoldHeading))return out;
  progress=std::clamp(progress,0.,route.length());
  const auto origin=route.sample(progress);
  Eigen::Vector2d forward=(route.sample(std::min(route.length(),progress+.2))-origin).head<2>();
  if(forward.norm()<1e-6)return out;
  forward.normalize();const Eigen::Vector2d left(-forward.y(),forward.x());
  const double current_side=(body-origin).head<2>().dot(left);
  const std::array<double,2> sides=current_side<-.1?std::array<double,2>{-1.,1.}:std::array<double,2>{1.,-1.};
  const auto collision_free=[&](const Eigen::Vector3d& point,double yaw) {
    if(out.target.queries>=query_limit||!solveAllowed(budget))return false;
    const int state=observed_evidence ? map.getInflateOccupancy(point,yaw) :
        map.getPlanningInflateOccupancy(point,yaw);
    out.target.observe(point,state,yaw);
    return state==0;
  };
  const auto body_support=nearestSupport(support,body.x(),body.y(),body.z()-support.source.body_reference_height_m);
  const bool modeled=explicitBodyModel(support);
  const auto model_body=modeled?modeledBody(support,body):std::optional<Eigen::Vector3d>{};
  if(modeled) {if(!model_body||std::abs(body.z()-model_body->z())>.15)return out;}
  else if(!body_support||std::abs(body.z()-body_support->z-support.source.body_reference_height_m)>.15)return out;
  // A measured entry-turn collision should first try translating while
  // turning. Keep the old ordering for normal target fallback and strict
  // callers. This is still a bounded guidance search in the SAME native map;
  // do not apply flat-height Bezier construction to stair support.
  bool forward_attempted=false;
  if constexpr(std::is_same_v<Support,MotionSupport>) {
    if(prefer_forward_bend&&!observed_evidence&&heading_policy==BodyHeadingPolicy::PathTangent) {
      forward_attempted=true;
      if(forwardSideBend(out,route,body,measured_yaw,progress,horizon,support,map,budget,query_limit,collision_free))
        return out;
    }
  }
  // At most 40 candidates. Prefer progress but allow a pure side step to gain
  // visibility. Once off the route, retain that side rather than oscillating.
  for(double advance:{.65,.40,.20,0.})for(double side:sides)for(double offset:{.45,.65,.85,1.05,1.25}) {
    if(std::abs(current_side)>.2&&side*current_side<0.)continue;
    if(!solveAllowed(budget)||out.target.queries>=query_limit) {
      out.target.reason="visible_side_target_budget_exhausted";return out;
    }
    ++out.candidates;
    const double arc=std::min(route.length(),progress+std::min(advance,horizon));
    const auto on_route=route.sample(arc);
    const Eigen::Vector2d xy=on_route.head<2>()+side*offset*left;
    const auto ground=nearestSupport(support,xy.x(),xy.y(),on_route.z()-support.source.body_reference_height_m);
    const auto model_target=modeled?modeledBody(support,{xy.x(),xy.y(),on_route.z()}):std::optional<Eigen::Vector3d>{};
    if(modeled?!model_target:!ground)continue;
    Eigen::Vector3d target=modeled?*model_target:Eigen::Vector3d(xy.x(),xy.y(),ground->z+support.source.body_reference_height_m);
    const auto displacement=(target-body).eval();
    if(displacement.head<2>().norm()<.25||displacement.norm()>std::min(2.,horizon)||
       !supportHeightAllowed(support,modeled?target.z()-model_body->z():ground->z-body_support->z,
           displacement.head<2>().norm()))continue;
    const double yaw=heading_policy==BodyHeadingPolicy::HoldHeading?measured_yaw:
        std::atan2(displacement.y(),displacement.x());
    if(!collision_free(target,yaw))continue;
    // Query the actual body rotation as well; a side target cannot ignore the
    // long rectangular footprint while it turns away from the route tangent.
    const double turn=std::atan2(std::sin(yaw-measured_yaw),std::cos(yaw-measured_yaw));
    const auto shape=map.bodyEnvelope();
    const int turns=std::max(1,int(std::ceil(std::abs(turn)*bodyExtent(shape)/
      std::max(.005,map.getResolution()*.5))));
    if(turns>128)continue;
    bool valid=true;
    for(int i=0;i<=turns&&valid;++i)valid=collision_free(body,measured_yaw+turn*double(i)/turns);
    if(!valid)continue;
    const int steps=std::max(1,int(std::ceil(displacement.head<2>().norm()/std::min(.025,map.getResolution()*.5))));
    if(steps>128)continue;
    std::vector<Eigen::Vector3d> path{body};
    double previous_z=modeled?model_body->z():body_support->z;
    Eigen::Vector2d previous_xy=body.head<2>();
    for(int i=1;i<=steps&&valid;++i) {
      const auto sample_xy=(body.head<2>()+displacement.head<2>()*(double(i)/steps)).eval();
      if(modeled) {
        const double expected_body_z=route.sample(progress+(arc-progress)*(double(i)/steps)).z();
        const auto sample=modeledBody(support,{sample_xy.x(),sample_xy.y(),expected_body_z});
        if(!sample||!supportHeightAllowed(support,sample->z()-previous_z,(sample_xy-previous_xy).norm())||
           !supportHeightAllowed(support,sample->z()-model_body->z(),(sample_xy-body.head<2>()).norm())) {
          valid=false;break;
        }
        valid=collision_free(*sample,yaw);if(valid)path.push_back(*sample);
        previous_z=sample->z();previous_xy=sample_xy;
        continue;
      }
      // The route supplies only the expected level; height is still read from
      // the original classified surface. At a stair/landing or overlapping
      // floors, XY proximity alone cannot pick another surface above/below us.
      const double expected_z=route.sample(progress+(arc-progress)*(double(i)/steps)).z()-
        support.source.body_reference_height_m;
      const auto p=nearestSupport(support,sample_xy.x(),sample_xy.y(),expected_z);
      if(!p||!supportHeightAllowed(support,p->z-previous_z,(sample_xy-previous_xy).norm())||
         !supportHeightAllowed(support,p->z-body_support->z,(sample_xy-body.head<2>()).norm())) {valid=false;break;}
      // Height comes only from the measured source support at this XY, never
      // a copy of the route centerline height onto an unobserved side floor.
      Eigen::Vector3d sample(sample_xy.x(),sample_xy.y(),p->z+support.source.body_reference_height_m);
      valid=collision_free(sample,yaw);if(valid)path.push_back(sample);
      previous_z=p->z;previous_xy=sample_xy;
    }
    if(!valid)continue;
    if constexpr(std::is_same_v<Support,MotionSupport>) {if(braking) {
      if(!map.isRawRaySnapshot()) {out.target.reason="private_raw_snapshot_required";return out;}
      const double remaining=budget?budget->remainingSeconds():.08;
      if(remaining<=0.) {out.target.reason="visible_side_target_budget_exhausted";return out;}
      const auto executable=validateStraightBrakingCorridor(map,support,*braking,body,target,frame,
          std::min(.08,remaining),heading_policy==BodyHeadingPolicy::HoldHeading?
            std::optional<double>(measured_yaw):std::nullopt);
      if(!executable.valid)continue;
    }}
    out.target.valid=true;out.target.arc=arc;out.target.point=path.back();
    out.target.reason="reference_target_visible_side";out.support_path=std::move(path);return out;
  }
  // Preserve every existing successful straight/rotation candidate. Only a
  // failed formal flat-ground detour tries the extra forward-bending family,
  // with the SAME query counter/deadline. Stair support and strict compatibility
  // policies are unchanged; they must not borrow flat side-floor geometry.
  if constexpr(std::is_same_v<Support,MotionSupport>) {
    if(!forward_attempted&&!observed_evidence&&heading_policy==BodyHeadingPolicy::PathTangent)
      forwardSideBend(out,route,body,measured_yaw,progress,horizon,support,map,budget,query_limit,collision_free);
  }
  if(!out.target.valid&&(!solveAllowed(budget)||out.target.queries>=query_limit))
    out.target.reason="visible_side_target_budget_exhausted";
  return out;
}
} // namespace side_target_detail

// The production target/A*/optimizer pipeline uses one geometry policy. Raw
// visibility/braking comparisons remain in the explicitly requested legacy
// API below; they are not another gate in formal task_follower_v1 commands.
inline VisibleReferenceTarget selectPlanningSideTarget(
    const DiscreteReference& route,const Eigen::Vector3d& body,double measured_yaw,
    double progress,double horizon,const MotionSupport& support,GridMap& map,const std::string& frame,
    const SolveBudget::Ptr& budget,std::size_t query_limit=1024,
    BodyHeadingPolicy heading_policy=BodyHeadingPolicy::PathTangent,bool prefer_forward_bend=false) {
  return side_target_detail::selectSideTarget(route,body,measured_yaw,progress,horizon,support,map,frame,
      budget,query_limit,side_target_detail::CollisionPolicy::PlanningGeometry,nullptr,heading_policy,prefer_forward_bend);
}

inline VisibleReferenceTarget selectPlanningSideTarget(
    const DiscreteReference& route,const Eigen::Vector3d& body,double measured_yaw,
    double progress,double horizon,const PlanningSupport& support,GridMap& map,const std::string& frame,
    const SolveBudget::Ptr& budget,std::size_t query_limit=1024,
    BodyHeadingPolicy heading_policy=BodyHeadingPolicy::PathTangent,bool prefer_forward_bend=false) {
  // Flat behavior is deliberately identical to the existing implementation.
  if(const auto* flat=support.flatSupport())return selectPlanningSideTarget(route,body,measured_yaw,
      progress,horizon,*flat,map,frame,budget,query_limit,heading_policy,prefer_forward_bend);
  return side_target_detail::selectSideTarget(route,body,measured_yaw,progress,horizon,support,map,frame,
      budget,query_limit,side_target_detail::CollisionPolicy::PlanningGeometry,nullptr,heading_policy);
}

// Existing strict API is retained for callers that explicitly request an
// observed-free side corridor. Never substitute it for motion authorization.
inline VisibleReferenceTarget selectVisibleSideTarget(
    const DiscreteReference& route,const Eigen::Vector3d& body,double measured_yaw,
    double progress,double horizon,const MotionSupport& support,GridMap& map,const std::string& frame,
    const SolveBudget::Ptr& budget,std::size_t query_limit=1024,const BrakingModel* braking=nullptr,
    BodyHeadingPolicy heading_policy=BodyHeadingPolicy::PathTangent) {
  return side_target_detail::selectSideTarget(route,body,measured_yaw,progress,horizon,support,map,frame,
      budget,query_limit,side_target_detail::CollisionPolicy::ObservedEvidence,braking,heading_policy);
}
} // namespace scan_planner
