#include <gtest/gtest.h>
#include <plan_manage/final_endpoint_reseed.hpp>
#include <plan_manage/reference_target.hpp>
#include <plan_manage/collision_reference.hpp>

using Point=Eigen::Vector3d;
using scan_planner::DiscreteReference;
using scan_planner::ReferenceTargetOptions;
using scan_planner::selectReferenceTarget;

namespace {
DiscreteReference line(double length=8.) {
  DiscreteReference path;
  path.set({Point(0,0,.55),Point(length,0,.55)});
  return path;
}
int freeMap(const Point &,double) { return 0; }
}  // namespace

TEST(ReferenceTarget, UnobstructedNominalEndpointIsUnchanged) {
  const auto path=line();
  const auto result=selectReferenceTarget(path,path.points.front(),0.,4.,{},freeMap);
  ASSERT_TRUE(result.valid);
  EXPECT_DOUBLE_EQ(result.arc,4.);
  EXPECT_TRUE(result.point.isApprox(Point(4,0,.55)));
  EXPECT_EQ(result.reason,"reference_target_nominal");
  EXPECT_LE(result.queries,4096U);
  EXPECT_EQ(result.queries,result.free_queries);
  EXPECT_EQ(result.unknown_queries+result.occupied_queries+result.outside_queries,0U);
  EXPECT_FALSE(result.has_first_blocked);
  EXPECT_TRUE(result.blocked_points.empty());
}

TEST(ReferenceTarget, HorizonObstacleUsesForwardExitAndVerifiedSideDetour) {
  const auto path=line();
  const auto occupancy=[](const Point &p,double) {
    return p.x()>=2.7 && p.x()<=3.4 && std::abs(p.y())<=.25 ? 1:0;
  };
  const auto result=selectReferenceTarget(path,path.points.front(),0.,3.,{},occupancy);
  ASSERT_TRUE(result.valid);
  EXPECT_GT(result.arc,3.4);
  EXPECT_LE(result.arc,4.);
  EXPECT_EQ(result.reason,"reference_target_forward");
  int searches=0;
  const auto search=[&](const Point &a,const Point &b) {
    ++searches;
    return std::vector<Point>{a,Point(a.x(),.7,a.z()),Point(b.x(),.7,b.z()),b};
  };
  std::vector<Point> detour;
  std::string reason;
  ASSERT_TRUE(scan_planner::buildCollisionAwareReference(
      path.slice(0.,result.arc,path.points.front()),.08,occupancy,search,detour,reason)) << reason;
  EXPECT_EQ(searches,1);
  EXPECT_EQ(reason,"reference_detour_ready");
  ASSERT_FALSE(detour.empty());
  EXPECT_TRUE(detour.back().isApprox(result.point));
  bool lateral=false;
  for (std::size_t i=1;i<detour.size();++i) {
    EXPECT_TRUE(scan_planner::collisionFreeSegment(detour[i-1],detour[i],.01,occupancy));
    EXPECT_NEAR(detour[i].z(),.55,1e-12);
    lateral|=detour[i].y()>.6;
  }
  EXPECT_TRUE(lateral);
}

TEST(ReferenceTarget, BlockedCorridorCannotBeConvertedToSuccessfulSeed) {
  const auto path=line();
  // A full-width wall blocks every possible XY detour at the allowed Z.
  const auto occupancy=[](const Point &p,double) {
    if (std::abs(p.y())>1.) return -1;
    return p.x()>=1. && p.x()<=2. ? 1:0;
  };
  const auto target=selectReferenceTarget(path,path.points.front(),0.,3.,{},occupancy);
  ASSERT_TRUE(target.valid); // Free target alone never authorizes a trajectory.
  std::vector<Point> detour;
  std::string reason;
  EXPECT_FALSE(scan_planner::buildCollisionAwareReference(
      path.slice(0.,target.arc,path.points.front()),.08,occupancy,
      [](const Point &,const Point &){return std::vector<Point>{};},detour,reason));
  EXPECT_EQ(reason,"failed_reference_search");
}

TEST(ReferenceTarget, RollingMapBoundaryShortensHorizon) {
  const auto path=line();
  const auto result=selectReferenceTarget(path,path.points.front(),0.,4.,{},
      [](const Point &p,double){return p.x()>=3.5 ? -1:0;});
  ASSERT_TRUE(result.valid);
  EXPECT_GE(result.arc,2.);
  EXPECT_LT(result.arc,3.5);
  EXPECT_EQ(result.reason,"reference_target_shortened");
}

TEST(ReferenceTarget, DoesNotCrossOutOfMapGapToReenterLaterFreeReference) {
  const auto path=line();
  const auto result=selectReferenceTarget(path,path.points.front(),0.,4.,{},
      [](const Point &p,double){return p.x()>=1. && p.x()<=2. ? -1:0;});
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason,"failed_reference_target_occupied");
}

TEST(ReferenceTarget, StairsRetainOrderedHeightAndEveryTurn) {
  DiscreteReference path;
  path.set({Point(0,0,.55),Point(2,0,.55),Point(2,2,1.55),
            Point(0,2,2.55),Point(0,0,3.55),Point(2,0,3.55)});
  const double nominal=path.arc[2];
  const auto occupancy=[](const Point &p,double) {
    // Same XY on a different floor does not imply the same occupancy.
    return (p-Point(2,2,1.55)).norm()<.18 ? 1:0;
  };
  const auto result=selectReferenceTarget(path,path.points.front(),0.,nominal,{},occupancy);
  ASSERT_TRUE(result.valid);
  EXPECT_GT(result.arc,nominal);
  EXPECT_LE(result.arc,nominal+1.);
  EXPECT_TRUE(result.point.isApprox(path.sample(result.arc)));
  EXPECT_GT(result.point.z(),1.55);
  EXPECT_LT(result.point.z(),2.55);
  const auto selected=path.slice(0.,result.arc,path.points.front());
  bool lower_turn=false, landing=false;
  for (const auto &point:selected) {
    lower_turn|=point.isApprox(path.points[1]);
    landing|=point.isApprox(path.points[2]);
  }
  EXPECT_TRUE(lower_turn);
  EXPECT_TRUE(landing);
  const auto upper=selectReferenceTarget(path,path.points[4],path.arc[4],1.,{},occupancy);
  ASSERT_TRUE(upper.valid);
  EXPECT_TRUE(upper.point.isApprox(Point(1,0,3.55)));
}

TEST(ReferenceTarget, CannotUseBodyProximityAtCrossingAsSuccessfulAdvance) {
  DiscreteReference path;
  path.set({Point(0,0,.55),Point(2,0,.55),Point(2,2,.55),
            Point(0,2,.55),Point(0,0,.55),Point(1,0,.55)});
  ReferenceTargetOptions options;
  options.forward_margin=0.; options.backward_margin=0.;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,8.,options,freeMap);
  EXPECT_FALSE(result.valid);
}

TEST(ReferenceTarget, FullyBlockedTargetWindowDoesNotRetreatToRobot) {
  const auto path=line();
  ReferenceTargetOptions options;
  options.backward_margin=5.;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,3.,options,
      [](const Point &p,double){return p.x()>.1 ? 1:0;});
  EXPECT_FALSE(result.valid);
}

TEST(ReferenceTarget, ShortFinalLegStillRequiresRealNonHoverDisplacement) {
  const auto short_path=line(.25);
  const auto actual_leg=selectReferenceTarget(short_path,short_path.points.front(),0.,4.,{},freeMap);
  ASSERT_TRUE(actual_leg.valid);
  EXPECT_DOUBLE_EQ(actual_leg.arc,.25);
  const auto reached_path=line(.15);
  EXPECT_FALSE(selectReferenceTarget(reached_path,reached_path.points.front(),0.,4.,{},freeMap).valid);
}
TEST(ReferenceTarget, TypedFinalGoalCanReconnectAfterMeasuredProgressReachedEndpoint) {
 const auto path=line(1.);const Point body(1.3,0.,.55);
 EXPECT_FALSE(selectReferenceTarget(path,body,path.length(),4.,{},freeMap).valid);
 ReferenceTargetOptions options;
 options.final_endpoint_reseed=scan_planner::FinalEndpointReseed{path.points.back(),.2,.15,true};
 const auto result=selectReferenceTarget(path,body,path.length(),4.,options,freeMap);
 ASSERT_TRUE(result.valid);EXPECT_EQ(result.reason,"reference_target_final_endpoint_reseed");
 EXPECT_DOUBLE_EQ(result.arc,path.length());EXPECT_TRUE(result.point.isApprox(path.points.back()));
 const auto connector=path.slice(path.length(),result.arc,body);
 ASSERT_EQ(connector.size(),2U);EXPECT_TRUE(connector.front().isApprox(body));
 EXPECT_TRUE(connector.back().isApprox(path.points.back()));EXPECT_EQ(path.points.size(),2U);
}
TEST(ReferenceTarget, ExhaustedWindowIsNotAnObstacleAndNewWindowCanAdvance) {
 const auto path=line(1.);std::size_t queries=0;
 const auto occupancy=[&](const Point&,double){++queries;return 0;};
 const Point body(1.,0.,.55);
 const auto exhausted=selectReferenceTarget(path,body,path.length(),4.,{},occupancy);
 EXPECT_FALSE(exhausted.valid);EXPECT_EQ(exhausted.reason,"waiting_reference_extension");
 EXPECT_EQ(queries,0U);EXPECT_EQ(exhausted.queries,0U);
 EXPECT_TRUE(exhausted.point.isApprox(body));
 const auto extended=selectReferenceTarget(line(5.),body,path.length(),4.,{},occupancy);
 EXPECT_TRUE(extended.valid);EXPECT_GT(extended.point.x(),body.x());
 EXPECT_GT(queries,0U);
}
TEST(ReferenceTarget, FinalEndpointReconnectRequiresSameGoalSupportAndOutsideExistingTolerance) {
 const auto path=line(1.);ReferenceTargetOptions options;
 options.final_endpoint_reseed=scan_planner::FinalEndpointReseed{Point(2.,0.,.55),.2,.15,true};
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.3,0.,.55),path.length(),4.,options,freeMap).valid);
 options.final_endpoint_reseed->goal=path.points.back();
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.19,0.,.55),path.length(),4.,options,freeMap).valid);
 options.final_endpoint_reseed->actual_and_endpoint_supported=false;
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.3,0.,.55),path.length(),4.,options,freeMap).valid);
 options.final_endpoint_reseed->actual_and_endpoint_supported=true;
 options.final_endpoint_reseed->goal_xy_tolerance=std::numeric_limits<double>::quiet_NaN();
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.3,0.,.55),path.length(),4.,options,freeMap).valid);
}
TEST(ReferenceTarget, NativeConnectionReseedCanSelectFinalEndpointInsideGoalToleranceWithoutNearZeroSolve) {
 const auto path=line(1.);ReferenceTargetOptions options;
 options.final_endpoint_reseed=scan_planner::FinalEndpointReseed{path.points.back(),.2,.15,true,true,.15};
 EXPECT_TRUE(selectReferenceTarget(path,Point(1.16,0.,.55),path.length(),4.,options,freeMap).valid);
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.15,0.,.55),path.length(),4.,options,freeMap).valid);
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.00001,0.,.55),path.length(),4.,options,freeMap).valid);
 options.final_endpoint_reseed->measured_connection_reseed=false;
 EXPECT_FALSE(selectReferenceTarget(path,Point(1.16,0.,.55),path.length(),4.,options,freeMap).valid);
}
TEST(ReferenceTarget, FinalEndpointReconnectRejectsOccupiedUnknownOutsideAndBlockedApproachHeading) {
 const auto path=line(1.);ReferenceTargetOptions options;
 options.final_endpoint_reseed=scan_planner::FinalEndpointReseed{path.points.back(),.2,.15,true};
 for(int state:{1,2,-1}) {
   const auto result=selectReferenceTarget(path,Point(1.3,0.,.55),path.length(),4.,options,
     [=](const Point&,double){return state;});
   EXPECT_FALSE(result.valid);EXPECT_EQ(result.queries,1U);
 }
 const auto result=selectReferenceTarget(path,Point(1.3,0.,.55),path.length(),4.,options,
   [](const Point&,double yaw){return std::abs(yaw)>1. ? 2:0;});
 EXPECT_FALSE(result.valid);EXPECT_EQ(result.free_queries,1U);EXPECT_EQ(result.unknown_queries,1U);
}
TEST(ReferenceTarget, FinalEndpointSelectionStillRequiresCollisionCheckedActualConnector) {
 const auto path=line(1.);const Point body(1.4,0.,.55);ReferenceTargetOptions options;
 options.final_endpoint_reseed=scan_planner::FinalEndpointReseed{path.points.back(),.2,.15,true};
 const auto wall=[](const Point& p,double){return p.x()>1.1&&p.x()<1.2?1:0;};
 const auto target=selectReferenceTarget(path,body,path.length(),4.,options,wall);
 ASSERT_TRUE(target.valid);
 std::vector<Point> connector;std::string reason;
 EXPECT_FALSE(scan_planner::buildCollisionAwareReference(path.slice(path.length(),target.arc,body),.02,
   wall,[](const Point&,const Point&){return std::vector<Point>{};},connector,reason));
 EXPECT_EQ(reason,"failed_reference_search");
}

TEST(ReferenceTarget, QueryBudgetFailsClosedWithoutUnboundedWork) {
  const auto path=line(100.);
  ReferenceTargetOptions options;
  options.max_queries=10;
  int queries=0;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,20.,options,
      [&](const Point &,double){++queries;return 0;});
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason,"failed_reference_search_budget");
  EXPECT_EQ(queries,0);
}

TEST(ReferenceTarget, InvalidConfigurationCannotAuthorizeEndpoint) {
  const auto path=line();
  ReferenceTargetOptions options;
  options.min_advance=-1.;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,3.,options,freeMap);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason,"failed_reference_geometry");
}

TEST(ReferenceTarget, FailureReportsActualUnknownOccupiedAndBoundaryQueries) {
  const auto path=line();
  ReferenceTargetOptions options;
  options.backward_margin=0.;
  std::vector<std::pair<Point,int>> observed;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,3.,options,
      [&](const Point &p,double) {
        const int value=p.x()<.5 ? 0 : p.x()<1. ? 2 : p.x()<1.5 ? 1 : -1;
        observed.emplace_back(p,value);
        return value;
      });
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason,"failed_reference_target_occupied");
  ASSERT_EQ(result.queries,observed.size());
  EXPECT_GT(result.free_queries,0U);
  EXPECT_GT(result.unknown_queries,0U);
  EXPECT_GT(result.occupied_queries,0U);
  EXPECT_EQ(result.outside_queries,1U); // original first-boundary stop retained
  EXPECT_EQ(result.queries,result.free_queries+result.unknown_queries+
                            result.occupied_queries+result.outside_queries);
  auto first=std::find_if(observed.begin(),observed.end(),[](const auto &v){return v.second!=0;});
  ASSERT_NE(first,observed.end());
  EXPECT_TRUE(result.has_first_blocked);
  EXPECT_TRUE(result.first_blocked.isApprox(first->first));
  EXPECT_EQ(result.first_blocked_value,2);
  ASSERT_EQ(result.blocked_points.size(),result.queries-result.free_queries);
  for (std::size_t i=0;i<result.blocked_points.size();++i)
    EXPECT_TRUE(result.blocked_points[i].isApprox((first+static_cast<long>(i))->first));
  EXPECT_TRUE(result.blocked_points.back().isApprox(observed.back().first));
}

TEST(ReferenceTarget, DiagnosticPointBudgetCannotChangeSelectionOrQueryCounts) {
  const auto path=line(30.);
  ReferenceTargetOptions options;
  const auto result=selectReferenceTarget(path,path.points.front(),0.,20.,options,
      [](const Point &,double){return 2;});
  EXPECT_FALSE(result.valid);
  EXPECT_GT(result.queries,scan_planner::ReferenceTargetResult::max_blocked_points);
  EXPECT_EQ(result.unknown_queries,result.queries);
  EXPECT_EQ(result.blocked_points.size(),scan_planner::ReferenceTargetResult::max_blocked_points);
  EXPECT_DOUBLE_EQ(result.arc,20.);
  EXPECT_TRUE(result.first_blocked.isApprox(path.points.front()));
}

TEST(ReferenceTarget, SuccessfulTargetKeepsMixedQueryStatisticsWithoutChangingChoice) {
  const auto path=line();
  const auto result=selectReferenceTarget(path,path.points.front(),0.,3.,{},
      [](const Point &p,double){return p.x()>=2.7 && p.x()<=3.4 ? 1:0;});
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.reason,"reference_target_forward");
  EXPECT_GT(result.arc,3.4);
  EXPECT_EQ(result.occupied_queries,result.blocked_points.size());
  EXPECT_EQ(result.queries,result.free_queries+result.occupied_queries);
  EXPECT_EQ(result.unknown_queries,0U);
}

TEST(ReferenceTarget, OffCenterlineReissueNeverTargetsTheBodyConnector) {
  // Box detour: body .45 m beside the route; the inflated box and the unknown
  // space behind it block the centerline from y=1.2 to the window end.
  const Point body(.45,1.,.55);
  std::vector<Point> waypoints;
  for (int i=0;i<=20;++i) waypoints.emplace_back(0.,1.+.1*i,.55);
  DiscreteReference path;
  const double begin=scan_planner::setReferenceFromBody(path,body,waypoints);
  EXPECT_NEAR(begin,.45,1e-9);
  EXPECT_TRUE(path.sample(begin).isApprox(waypoints.front()));
  const auto occupancy=[](const Point &p,double) {
    return std::abs(p.x())<=.3 && p.y()>=1.2 ? 1:0;
  };
  const double progress=path.project(body,begin,std::min(path.length(),begin+2.));
  EXPECT_NEAR(progress,begin,1e-9);
  // No route target exists: the caller must use the observed side target,
  // whose origin/tangent is now the route (not the lateral connector).
  const auto result=selectReferenceTarget(path,body,progress,2.,{},occupancy);
  EXPECT_FALSE(result.valid);
  // The legacy zero-progress start picked the centerline beside the box.
  const auto legacy=selectReferenceTarget(path,body,0.,2.,{},occupancy);
  ASSERT_TRUE(legacy.valid);
  EXPECT_EQ(legacy.reason,"reference_target_shortened");
  EXPECT_LT(legacy.point.y(),1.2);
  EXPECT_LT(std::abs(legacy.point.x()),.2);
}

TEST(ReferenceTarget, OnRouteBodyKeepsZeroRouteBegin) {
  DiscreteReference path;
  const double begin=scan_planner::setReferenceFromBody(path,Point(0,0,.55),
      {Point(0,0,.55),Point(3,0,.55)});
  EXPECT_NEAR(begin,0.,1e-9);
  EXPECT_NEAR(path.length(),3.,1e-9);
  EXPECT_THROW(scan_planner::setReferenceFromBody(path,Point(0,0,.55),{}),std::invalid_argument);
}

TEST(ReferenceTarget, EndpointMustBeObservedAtTheSearchApproachHeading) {
  // static_box_04/05: free at the route tangent, unknown at the start->end
  // heading that native A* checks. Such an endpoint is never adopted.
  const auto path=line();
  const Point body(0.,.8,.55);
  const auto occupancy=[](const Point &p,double yaw) {
    return p.x()>=1.9 && std::abs(yaw)>1e-3 ? 2:0;
  };
  const auto tangent_only=selectReferenceTarget(path,body,0.,2.,{},
      [](const Point &,double){return 0;});
  ASSERT_TRUE(tangent_only.valid);
  EXPECT_NEAR(tangent_only.arc,2.,1e-9);
  const auto result=selectReferenceTarget(path,body,0.,2.,{},occupancy);
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.reason,"reference_target_shortened");
  EXPECT_LT(result.arc,1.9);
  EXPECT_GT(result.unknown_queries,0U);
  EXPECT_EQ(result.queries,result.free_queries+result.unknown_queries+
                            result.occupied_queries+result.outside_queries);
  // Fully unknown at every approach heading: invalid, never unknown-as-free.
  const auto none=selectReferenceTarget(path,body,0.,2.,{},
      [](const Point &,double yaw){return std::abs(yaw)>1e-3 ? 2:0;});
  EXPECT_FALSE(none.valid);
}

TEST(ReferenceTarget, ShortReversingPortalRemainsAnIntermediateCollisionCheckedSolve) {
  const auto incoming=line(1.);ReferenceTargetOptions options;options.reversing_portal=true;
  for(double gap:{.125,.15,.175,.199,.20}) {
    const Point body(1.-gap,0.,.55);
    const auto target=selectReferenceTarget(incoming,body,1.-gap,4.,options,freeMap);
    ASSERT_TRUE(target.valid)<<gap;ASSERT_EQ(target.reason,"reference_target_reversing_portal");
    EXPECT_TRUE(target.point.isApprox(incoming.points.back()));
    const auto points=incoming.slice(1.-gap,target.arc,body);
    EXPECT_TRUE(scan_planner::shortPortalApproachAllowed(true,points,body,target.point,false));
    EXPECT_FALSE(scan_planner::shortPortalApproachAllowed(false,points,body,target.point,false));
    EXPECT_FALSE(scan_planner::shortPortalApproachAllowed(true,points,body,target.point,true));
    for(int blocked:{-1,1,2}) {
      const auto bad=selectReferenceTarget(incoming,body,1.-gap,4.,options,
          [blocked](const Point&,double){return blocked;});
      EXPECT_FALSE(bad.valid);EXPECT_EQ(bad.first_blocked_value,blocked);
    }
    std::vector<Point> seed;std::string reason;
    EXPECT_FALSE(scan_planner::buildCollisionAwareReference(points,.01,
        [=](const Point& p,double){return p.x()>1.-gap*.7&&p.x()<1.-gap*.3?1:0;},
        [](const Point&,const Point&){return std::vector<Point>{};},seed,reason));
  }
}
