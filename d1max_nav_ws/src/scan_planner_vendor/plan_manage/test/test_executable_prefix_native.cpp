#include "native_local_follower_test_fixture.hpp"

namespace {
// These fixtures use production GridMap, ExecutionValidator and LocalFollower.
// Only acquisitions, clock and outgoing command delivery are isolated. A
// frozen-header build executes the identical far-obstacle input and records
// the old immediate hold; no alternative occupancy map or follower is used.
#ifdef D1MAX_EXPECT_LEGACY_FULL_REMAINDER
constexpr bool expect_executable_prefix=false;
#else
constexpr bool expect_executable_prefix=true;
#endif
w::TaggedBspline straightCurve(unsigned id=1) {
  return tag(id,{0.,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
}
bool prefixProof(const w::TrajectoryValidation& p) {
  return p.valid&&p.remaining_curve&&!p.whole_curve&&p.reason=="occupied_ahead_replanning"&&
    p.checked_to_time>p.valid_start_time&&p.checked_to_time<p.curve_duration;
}
struct Tick {
  std::optional<w::TrajectoryValidation> proof;
  w::MotionDemand demand;
  std::optional<w::LocalMotionCommand> command;
};
Tick tick(Integrated& f,double now,double x,double vx,unsigned sequence) {
  f.acquire(now,x,vx);const auto ns=t::timeNs(t::stamp(now));
  f.native.progressAt(f.progress(now),now);Tick out;
  out.proof=Access::checkCurve(f.native,f.map,ns,true);
  EXPECT_TRUE(out.proof);if(out.proof){EXPECT_TRUE(f.follower.validation(*out.proof));}
  const auto grant=lease(now,sequence);EXPECT_TRUE(f.follower.lease(grant,now));
  EXPECT_TRUE(f.native.taskLeaseAt(grant,ns));
  EXPECT_TRUE(f.native.commit(f.follower.geometryPermit(now)));
  out.demand=f.follower.step(now,now-90.);
  f.native.demandAt(out.demand,ns,[&](const auto& c){out.command=c;});
  f.native.progressAt(f.progress(now),now);return out;
}
void expectMoving(const Tick& sample) {
  ASSERT_TRUE(sample.proof);EXPECT_TRUE(sample.proof->valid)<<sample.proof->reason;
  EXPECT_FALSE(sample.demand.hold)<<sample.demand.reason;
  ASSERT_TRUE(sample.command);EXPECT_FALSE(sample.command->hold)<<sample.command->reason;
  EXPECT_GT(sample.command->velocity.linear.x,0.);
}
}

TEST(ExecutablePrefixNative,FarObstacleKeepsCurrentMotionAndRequestsOneReplan) {
  Integrated f(true,false,{},straightCurve());
  expectMoving(tick(f,100.05,.015,.3,1));
  // The raw occupied voxel lies ahead of the current box, but inside the
  // later swept box. Its native footprint, not Euclidean point distance,
  // determines the finite stopping endpoint.
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto next=tick(f,100.10,.03,.3,2);ASSERT_TRUE(next.proof);
  RecordProperty("current_demand_x",std::to_string(next.demand.velocity.linear.x));
  RecordProperty("current_demand_hold",next.demand.hold?1:0);
  RecordProperty("checked_to_time",std::to_string(next.proof->checked_to_time));
  RecordProperty("curve_duration",std::to_string(next.proof->curve_duration));
  RecordProperty("native_reason",next.proof->reason);
  if(expect_executable_prefix) {
    expectMoving(next);EXPECT_TRUE(prefixProof(*next.proof));
  } else {
    EXPECT_FALSE(next.proof->valid);EXPECT_EQ(next.proof->reason,"occupied");
    EXPECT_TRUE(next.demand.hold);EXPECT_DOUBLE_EQ(next.demand.velocity.linear.x,0.);
    ASSERT_TRUE(next.command);EXPECT_TRUE(next.command->hold);
  }
  const auto replan=f.native.consumeCommittedCollisionAt(100100000000LL);
  ASSERT_TRUE(replan);EXPECT_EQ(replan->trajectory_id,1);
  EXPECT_FALSE(f.native.consumeCommittedCollisionAt(100100000000LL));
  for(unsigned i=3;i<=6;++i) {
    const double now=100.+.05*i;const auto refreshed=tick(f,now,.3*(now-100.),.3,i);
    ASSERT_TRUE(refreshed.proof);
    if(expect_executable_prefix)expectMoving(refreshed);
    EXPECT_FALSE(f.native.consumeCommittedCollisionAt(t::timeNs(t::stamp(now))));
    EXPECT_EQ(f.native.committedTrajectory(),1);
    EXPECT_EQ(refreshed.proof->version.route_hash,version().route_hash);
  }
}

// The frozen baseline runs the identical far-obstacle scenario above. These
// additional new-contract cases use APIs absent from its archived headers.
#ifndef D1MAX_EXPECT_LEGACY_FULL_REMAINDER
TEST(ExecutablePrefixNative,CandidateStillNeedsItsEntireCurveAndCannotReplaceWithBlockedTail) {
  Integrated f(true,false,{},straightCurve());
  expectMoving(tick(f,100.05,.015,.3,1));GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto current=tick(f,100.10,.03,.3,2);expectMoving(current);
  auto candidate=tag(2,{.03,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
  candidate.join_source_stamp=candidate.trajectory.start_time=t::stamp(100.10);
  f.native.candidate(candidate,f.reference,f.heading);ASSERT_TRUE(f.follower.candidate(candidate));
  const auto proof=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(proof);EXPECT_FALSE(proof->valid);EXPECT_EQ(proof->reason,"occupied");
  EXPECT_TRUE(proof->whole_curve);EXPECT_FALSE(prefixProof(*proof));
  EXPECT_TRUE(f.follower.validation(*proof));EXPECT_FALSE(f.follower.tryCommit(100.10,10.10));
  EXPECT_EQ(f.native.committedTrajectory(),1);
  expectMoving(tick(f,100.15,.045,.3,3));
}

TEST(ExecutablePrefixNative,MeasuredResponseAboveCommandCapDoesNotRejectDistantPrefix) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto current=tick(f,100.10,.0305,.31,2);expectMoving(current);
  ASSERT_TRUE(current.proof);EXPECT_TRUE(prefixProof(*current.proof));
  ASSERT_TRUE(current.command);EXPECT_LE(current.command->velocity.linear.x,.3);
}

TEST(ExecutablePrefixNative,FutureBodyPreservesOriginalRejectionWithAndWithoutPrefix) {
  // Planning-body admission and actual command-source admission have distinct
  // existing contracts. A prefix must neither tighten nor relax the latter.
  for(const bool blocked_ahead:{false,true}) {
    Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
    if(blocked_ahead)GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
    const auto current=tick(f,100.10,.03,.3,2);expectMoving(current);
    auto in_flight=current.demand;++in_flight.sequence;
    const auto acquired=body(100.11,.033,.3);geometry_msgs::msg::Twist twist;twist.linear.x=.3;
    f.native.body({acquired.position,acquired.orientation,100.11,"odom"},twist,100110000000LL);
    std::optional<w::LocalMotionCommand> command;
    f.native.demandAt(in_flight,100100000000LL,[&](const auto& c){command=c;});
    EXPECT_FALSE(command);
    EXPECT_EQ(Access::diagnostics(f.native).stage,scan_planner::MotionCheckStage::BodySourceExpired);
  }
}

TEST(ExecutablePrefixNative,ActualBodyCollisionStillStopsImmediately) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{.20,0.,.55},2.);
  const auto collision=tick(f,100.10,.03,.3,2);ASSERT_TRUE(collision.proof);
  EXPECT_FALSE(collision.proof->valid);EXPECT_EQ(collision.proof->reason,"occupied");
  EXPECT_TRUE(collision.demand.hold);EXPECT_DOUBLE_EQ(collision.demand.velocity.linear.x,0.);
  ASSERT_TRUE(collision.command);EXPECT_TRUE(collision.command->hold);
  EXPECT_DOUBLE_EQ(collision.command->velocity.linear.x,0.);
  scan_planner::CommittedCollisionContext context;
  ASSERT_TRUE(f.native.consumeCommittedCollisionAt(100100000000LL,&context));
  EXPECT_EQ(context.phase,scan_planner::CurveCheckPhase::Entry);
  EXPECT_TRUE(context.actual_body_checked);EXPECT_FALSE(context.actual_body_clear);
  EXPECT_FALSE(context.requestsEntryRecovery());
  EXPECT_FALSE(f.native.committedEntryRecoveryCurrent(version(),1));
}

TEST(ExecutablePrefixNative,BlockedEntryTurnStopsEvenWhenActualAndJoinedFootprintsAreClear) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  const double yaw=std::acos(-1.)/2.;auto acquired=body(100.10,.03,0.);
  acquired.orientation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(f.follower.body(acquired,100.10,10.10));
  geometry_msgs::msg::Twist stopped;
  f.native.body({acquired.position,acquired.orientation,100.10,"odom"},stopped,100100000000LL);
  GridMapTestAccess::acquire(f.map,100100000000LL);
  GridMapTestAccess::voxel(f.map,{.35,.35,.55},2.);
  // The long box corner hits only at an intermediate entry orientation.
  EXPECT_EQ(f.map.getPlanningInflateOccupancy(acquired.position,0.),0);
  EXPECT_EQ(f.map.getPlanningInflateOccupancy(acquired.position,yaw),0);
  f.native.progressAt(f.progress(100.10),100.10);
  const auto proof=Access::checkCurve(f.native,f.map,100100000000LL,true);
  ASSERT_TRUE(proof);EXPECT_FALSE(proof->valid);EXPECT_EQ(proof->reason,"occupied");
  ASSERT_TRUE(f.follower.validation(*proof));
  const auto grant=lease(100.10,2);ASSERT_TRUE(f.follower.lease(grant,100.10));
  ASSERT_TRUE(f.native.taskLeaseAt(grant,100100000000LL));
  ASSERT_TRUE(f.native.commit(f.follower.geometryPermit(100.10)));
  const auto demand=f.follower.step(100.10,10.10);
  EXPECT_TRUE(demand.hold);EXPECT_DOUBLE_EQ(demand.velocity.linear.x,0.);
  std::optional<w::LocalMotionCommand> command;
  f.native.demandAt(demand,100100000000LL,[&](const auto& c){command=c;});
  ASSERT_TRUE(command);EXPECT_TRUE(command->hold);
  scan_planner::CommittedCollisionContext context;
  ASSERT_TRUE(f.native.consumeCommittedCollisionAt(100100000000LL,&context));
  EXPECT_EQ(context.phase,scan_planner::CurveCheckPhase::Entry);
  EXPECT_TRUE(context.actual_body_clear);EXPECT_TRUE(context.requestsEntryRecovery());
  EXPECT_FALSE(f.native.consumeBlockedEntry()); // Native facts, no MotionValidation echo.
  EXPECT_TRUE(f.native.committedEntryRecoveryCurrent(version(),1));
  EXPECT_FALSE(f.native.committedEntryRecoveryCurrent(version(),2));
  // A replacement's failure is not a new completed result for the incumbent.
  auto candidate=tag(2,{.03,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
  candidate.join_source_stamp=candidate.trajectory.start_time=t::stamp(100.10);
  f.native.candidate(candidate,f.reference,f.heading);
  const auto rejected=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(rejected);EXPECT_FALSE(rejected->valid);
  EXPECT_TRUE(f.native.committedEntryRecoveryCurrent(version(),1));
  const auto incomplete=Access::checkCurveRound(f.native,f.map,[]{return 100100000000LL;},
    0.,scan_planner::ValidationCycle::Clock::now(),true);
  EXPECT_FALSE(incomplete);EXPECT_TRUE(f.native.committedEntryRecoveryCurrent(version(),1));
  GridMapTestAccess::voxel(f.map,acquired.position,2.);
  const auto body_blocked=Access::checkCurve(f.native,f.map,100100000000LL,true);
  ASSERT_TRUE(body_blocked);EXPECT_FALSE(body_blocked->valid);
  EXPECT_FALSE(f.native.committedEntryRecoveryCurrent(version(),1));
  // An actual-body obstruction ends the first entry edge. After it clears,
  // the unchanged turn obstruction must rearm once for the same incumbent.
  GridMapTestAccess::voxel(f.map,acquired.position,-2.);
  const auto entry_again=Access::checkCurve(f.native,f.map,100100000000LL,true);
  ASSERT_TRUE(entry_again);EXPECT_FALSE(entry_again->valid);
  EXPECT_TRUE(f.native.committedEntryRecoveryCurrent(version(),1));
  ASSERT_TRUE(f.native.consumeCommittedCollisionAt(100100000000LL,&context));
  EXPECT_TRUE(context.requestsEntryRecovery());
  EXPECT_FALSE(f.native.consumeCommittedCollisionAt(100100000000LL));
  const auto duplicate_entry=Access::checkCurve(f.native,f.map,100100000000LL,true);
  ASSERT_TRUE(duplicate_entry);EXPECT_FALSE(duplicate_entry->valid);
  EXPECT_FALSE(f.native.consumeCommittedCollisionAt(100100000000LL));
}

TEST(ExecutablePrefixNative,ForwardCollisionUpgradesToEntryRecoveryOnceWithoutTaskOrCurveMutation) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  expectMoving(tick(f,100.10,.03,.3,2));
  scan_planner::CommittedCollisionContext context;
  ASSERT_TRUE(f.native.consumeCommittedCollisionAt(100100000000LL,&context));
  EXPECT_EQ(context.phase,scan_planner::CurveCheckPhase::ForwardCurve);
  EXPECT_FALSE(context.requestsEntryRecovery());
  // Same committed curve, now an actual entry turn is blocked. The body at
  // its acquired heading remains clear. A previously consumed far event must
  // not swallow this distinct recovery, nor repeatedly interrupt its worker.
  GridMapTestAccess::voxel(f.map,{.35,.35,.55},2.);
  const double yaw=std::acos(-1.)/2.;
  for(unsigned i=0;i<5;++i) {
    const double now=100.15+.05*i;const auto ns=t::timeNs(t::stamp(now));
    auto b=body(now,.03,0.);b.orientation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ());
    ASSERT_TRUE(f.follower.body(b,now,now-90.));
    f.native.body({b.position,b.orientation,now,"odom"},geometry_msgs::msg::Twist{},ns);
    GridMapTestAccess::acquire(f.map,ns);f.native.progressAt(f.progress(now),now);
    const auto proof=Access::checkCurve(f.native,f.map,ns,true);ASSERT_TRUE(proof);
    EXPECT_FALSE(proof->valid);EXPECT_EQ(proof->reason,"occupied");
    const auto event=f.native.consumeCommittedCollisionAt(ns,&context);
    if(i==0) {ASSERT_TRUE(event);EXPECT_TRUE(context.requestsEntryRecovery());}
    else EXPECT_FALSE(event);
    EXPECT_EQ(f.native.committedTrajectory(),1);EXPECT_EQ(proof->version.route_hash,version().route_hash);
    EXPECT_FALSE(f.native.consumeBlockedEntry());
  }
}

TEST(ExecutablePrefixNative,CancelledEntryQueryCannotPublishRecoveryForRetiredTask) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  const double yaw=std::acos(-1.)/2.;auto b=body(100.10,.03,0.);
  b.orientation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(f.follower.body(b,100.10,10.10));
  f.native.body({b.position,b.orientation,100.10,"odom"},geometry_msgs::msg::Twist{},100100000000LL);
  GridMapTestAccess::acquire(f.map,100100000000LL);GridMapTestAccess::voxel(f.map,{.35,.35,.55},2.);
  f.native.progressAt(f.progress(100.10),100.10);
  EXPECT_FALSE(Access::canceledCopiedCurve(f.native,f.map,100100000000LL));
  scan_planner::CommittedCollisionContext context;
  EXPECT_FALSE(f.native.consumeCommittedCollisionAt(100100000000LL,&context));
  EXPECT_FALSE(context.requestsEntryRecovery());EXPECT_EQ(f.native.committedTrajectory(),-1);
  EXPECT_FALSE(f.native.committedEntryRecoveryCurrent(version(),1));
}

TEST(ExecutablePrefixNative,CompletedClearSweepRearmsOneNewEntryRecoveryEdge) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  const double yaw=std::acos(-1.)/2.;scan_planner::CommittedCollisionContext context;
  for(unsigned i=0;i<3;++i) {
    const double now=100.10+.05*i;const auto ns=t::timeNs(t::stamp(now));
    auto b=body(now,.03,0.);b.orientation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ());
    ASSERT_TRUE(f.follower.body(b,now,now-90.));
    f.native.body({b.position,b.orientation,now,"odom"},geometry_msgs::msg::Twist{},ns);
    GridMapTestAccess::acquire(f.map,ns);GridMapTestAccess::voxel(f.map,{.35,.35,.55},i==1?-2.:2.);
    f.native.progressAt(f.progress(now),now);
    const auto proof=Access::checkCurve(f.native,f.map,ns,true);ASSERT_TRUE(proof);
    EXPECT_EQ(proof->valid,i==1)<<proof->reason;
    EXPECT_EQ(f.native.committedEntryRecoveryCurrent(version(),1),i!=1);
    const auto event=f.native.consumeCommittedCollisionAt(ns,&context);
    if(i==1) {EXPECT_FALSE(event);EXPECT_FALSE(context.requestsEntryRecovery());}
    else {ASSERT_TRUE(event);EXPECT_TRUE(context.requestsEntryRecovery());}
    EXPECT_FALSE(f.native.consumeCommittedCollisionAt(ns,&context));
    EXPECT_EQ(f.native.committedTrajectory(),1);
  }
}

TEST(ExecutablePrefixNative,InFlightDemandCannotCrossNewlyShortenedPrefix) {
  Integrated f(true,false,{},straightCurve());const auto first=tick(f,100.05,.015,.3,1);expectMoving(first);
  auto in_flight=first.demand;++in_flight.sequence;
  f.acquire(100.06,.018,.3);f.native.progressAt(f.progress(100.06),100.06);
  // The current box is clear; the remaining original command interval no
  // longer fits the new finite domain. This is not another map collision test.
  GridMapTestAccess::voxel(f.map,{.50,0.,.55},2.);
  const auto proof=Access::checkCurve(f.native,f.map,100060000000LL,true);
  ASSERT_TRUE(proof);ASSERT_TRUE(prefixProof(*proof))<<proof->reason;
  unsigned nonzero=0;
  f.native.demandAt(in_flight,100060000000LL,[&](const auto& c){if(!c.hold)++nonzero;});
  EXPECT_EQ(nonzero,0U);
  EXPECT_TRUE(f.follower.validation(*proof));
  EXPECT_EQ(f.native.committedTrajectory(),1);
}

TEST(ExecutablePrefixNative,SpliceInsideClearPrefixCanProceedButBlockedTailCannotCommit) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto current=tick(f,100.10,.03,.3,2);expectMoving(current);
  const auto splice=f.native.plannedSpliceAt(version(),100100000000LL,.05,.8);
  ASSERT_TRUE(splice);ASSERT_TRUE(current.proof);
  EXPECT_LT(splice->wire.splice_curve_time,current.proof->checked_to_time);
  ASSERT_TRUE(f.prepareTail(100.10,2,5));
  const auto pending=Access::pendingCurve(f.native);ASSERT_TRUE(pending);
  const auto proof=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(proof);ASSERT_TRUE(proof->valid)<<proof->reason;EXPECT_TRUE(proof->whole_curve);
  EXPECT_TRUE(f.native.pendingSpliceDispositionAt(version(),100100000000LL).keep);
  EXPECT_EQ(f.native.committedTrajectory(),1); // A future seam is not a new command yet.
}

TEST(ExecutablePrefixNative,ValidatedReplacementCommitsAndContinuesWithoutOldPrefix) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto incumbent=tick(f,100.10,.03,.3,2);expectMoving(incumbent);
  ASSERT_TRUE(incumbent.proof);ASSERT_TRUE(prefixProof(*incumbent.proof));
  auto replacement=tag(2,{.03,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
  replacement.trajectory.pos_pts.resize(9);replacement.trajectory.yaw_pts.resize(9);
  replacement.trajectory.knots.resize(13);freezeHeading(replacement);
  replacement.join_source_stamp=replacement.trajectory.start_time=t::stamp(100.10);
  f.native.candidate(replacement,f.reference,f.heading);ASSERT_TRUE(f.follower.candidate(replacement));
  const auto proof=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(proof);ASSERT_TRUE(proof->valid)<<proof->reason;EXPECT_TRUE(proof->whole_curve);
  ASSERT_TRUE(f.follower.validation(*proof));
  const auto commit=f.follower.tryCommit(100.10,10.10);
  ASSERT_TRUE(commit)<<f.follower.candidateReason();EXPECT_EQ(commit->expected_trajectory_id,1);
  ASSERT_TRUE(f.native.localCommitAt(*commit,100100000000LL));
  EXPECT_EQ(f.native.committedTrajectory(),2);
  const auto resumed=tick(f,100.15,.045,.3,3);expectMoving(resumed);
  ASSERT_TRUE(resumed.proof);EXPECT_FALSE(prefixProof(*resumed.proof));
  EXPECT_DOUBLE_EQ(resumed.proof->checked_to_time,resumed.proof->curve_duration);
  EXPECT_EQ(resumed.demand.trajectory_id,2);
  EXPECT_EQ(resumed.demand.version.route_hash,incumbent.demand.version.route_hash);
  EXPECT_GE(resumed.demand.velocity.linear.x,incumbent.demand.velocity.linear.x);
}

TEST(ExecutablePrefixNative,ClearPrefixBoundaryWaitKeepsTaskAndRequestsMeasuredReseed) {
  Integrated f(true,false,{},straightCurve());const auto initial=tick(f,100.05,.015,.3,1);
  expectMoving(initial);ASSERT_TRUE(initial.command);
  const auto curve=scan_planner::decodeSpliceCurve(straightCurve().trajectory);ASSERT_TRUE(curve);
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  // This declared ideal command-response simulation drives actual body
  // acquisitions from the previous command, not from prerecorded bag motion.
  double x=.015,vx=initial.command->velocity.linear.x;
  bool waiting=false,terminal_reason_braking=false;
  for(unsigned i=2;i<=400&&!waiting;++i) {
    const double now=100.+.05*i;x+=vx*.05;
    const auto step=tick(f,now,x,vx,i);ASSERT_TRUE(step.proof);
    ASSERT_TRUE(step.proof->valid)<<step.proof->reason;ASSERT_TRUE(prefixProof(*step.proof));
    const auto& core=f.follower.controller();
    ASSERT_TRUE(step.command)<<"i="<<i<<" now="<<now<<" x="<<x<<" actual_vx="<<vx
      <<" demand_vx="<<step.demand.velocity.linear.x<<" reason="<<step.demand.reason
      <<" native="<<scan_planner::MotionCheckDiagnostics::name(Access::diagnostics(f.native).stage)
      <<" measured="<<core.progressTime()<<" prefix_end="<<step.proof->checked_to_time
      <<" remaining="<<core.collisionPrefixRemainingHorizontal()
      <<" demand_source="<<t::timeNs(step.demand.source_stamp)
      <<" body_source="<<t::timeNs(step.demand.body_source_stamp)
      <<" valid_until="<<t::timeNs(step.demand.valid_until);
    const auto prefix_endpoint=curve->evaluateDeBoorT(step.proof->checked_to_time);
    EXPECT_LE(x,prefix_endpoint.x()+1e-9)<<"actual body exceeded native clear prefix";
    const double next_vx=step.command->hold?0.:step.command->velocity.linear.x;
    EXPECT_LE(std::abs(next_vx-vx),config().max_acceleration*.05+1e-9)
      <<"native relay introduced a velocity step at i="<<i;
    vx=next_vx;
    // The reason can precede the final hold while the same limiter finishes
    // its last deceleration step. Only a real zero command starts the wait.
    waiting=step.demand.reason=="collision_prefix_waiting_replan"&&step.demand.hold;
    if(step.demand.reason=="collision_prefix_waiting_replan"&&!step.demand.hold) {
      terminal_reason_braking=true;EXPECT_GT(vx,0.);
    }
    if(waiting) {
      EXPECT_TRUE(step.demand.hold);EXPECT_DOUBLE_EQ(vx,0.);
      const auto progress=f.progress(now);
      EXPECT_TRUE(progress.valid);EXPECT_TRUE(progress.holding);
      EXPECT_EQ(progress.reason,"collision_prefix_waiting_replan");
      EXPECT_TRUE(f.native.finalEndpointConnectionNeedsReseed(version(),t::timeNs(t::stamp(now))));
      EXPECT_EQ(f.native.committedTrajectory(),1);EXPECT_EQ(progress.route_hash,version().route_hash);
      const auto request=f.native.consumeFormalReseedAt(t::timeNs(t::stamp(now)));
      ASSERT_TRUE(request);EXPECT_TRUE(request->actual_body);
      EXPECT_EQ(request->reason,"measured_collision_prefix_finished");
      EXPECT_FALSE(f.native.consumeFormalReseedAt(t::timeNs(t::stamp(now))));
      RecordProperty("boundary_body_x",std::to_string(x));
      RecordProperty("boundary_wait_time",std::to_string(now));
    }
    else if(i==2) {
      EXPECT_TRUE(f.native.consumeCommittedCollisionAt(t::timeNs(t::stamp(now))));
    }
  }
  EXPECT_TRUE(waiting);EXPECT_TRUE(terminal_reason_braking);
}

TEST(ExecutablePrefixNative,StandoffWaitStopsShortOfBlockedPrefixAndStillRequestsReseed) {
  // Same obstacle as above. The follower now keeps SCAN's clearance in reserve:
  // it stops short of the native prefix end (whose box already touches the
  // obstacle), still inside the same proof, and SCAN still gets the measured
  // prefix-finished reseed request from the same hold.
  auto c=config();c.collision_prefix_standoff_m=.28;
  Integrated f(true,false,{},straightCurve(),false,{},c);const auto initial=tick(f,100.05,.015,.3,1);
  expectMoving(initial);ASSERT_TRUE(initial.command);
  const auto curve=scan_planner::decodeSpliceCurve(straightCurve().trajectory);ASSERT_TRUE(curve);
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  double x=.015,vx=initial.command->velocity.linear.x,prefix_end_x=0.;bool waiting=false;
  for(unsigned i=2;i<=400&&!waiting;++i) {
    const double now=100.+.05*i;x+=vx*.05;
    const auto step=tick(f,now,x,vx,i);ASSERT_TRUE(step.proof);
    ASSERT_TRUE(step.proof->valid)<<step.proof->reason;ASSERT_TRUE(prefixProof(*step.proof));
    ASSERT_TRUE(step.command);
    prefix_end_x=curve->evaluateDeBoorT(step.proof->checked_to_time).x();
    EXPECT_LE(x,prefix_end_x+1e-9)<<"actual body exceeded native clear prefix";
    const double next_vx=step.command->hold?0.:step.command->velocity.linear.x;
    EXPECT_LE(std::abs(next_vx-vx),c.max_acceleration*.05+1e-9)<<"velocity step at i="<<i;
    vx=next_vx;
    waiting=step.demand.reason=="collision_prefix_waiting_replan"&&step.demand.hold;
    if(waiting) {
      EXPECT_DOUBLE_EQ(vx,0.);const auto progress=f.progress(now);
      EXPECT_TRUE(progress.valid);EXPECT_TRUE(progress.holding);
      EXPECT_EQ(progress.reason,"collision_prefix_waiting_replan");
      const auto request=f.native.consumeFormalReseedAt(t::timeNs(t::stamp(now)));
      ASSERT_TRUE(request);EXPECT_TRUE(request->actual_body);
      EXPECT_EQ(request->reason,"measured_collision_prefix_finished");
    } else if(i==2) {
      EXPECT_TRUE(f.native.consumeCommittedCollisionAt(t::timeNs(t::stamp(now))));
    }
  }
  ASSERT_TRUE(waiting);
  RecordProperty("standoff_body_x",std::to_string(x));RecordProperty("prefix_end_x",std::to_string(prefix_end_x));
  EXPECT_LE(x,prefix_end_x-c.collision_prefix_standoff_m+.03);
  EXPECT_GE(x,prefix_end_x-c.collision_prefix_standoff_m-.10);
}

TEST(ExecutablePrefixNative,LatePositivePublicationCannotReopenBlockedSuffix) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  f.acquire(100.10,.03,.3);f.native.progressAt(f.progress(100.10),100.10);
  std::optional<w::TrajectoryValidation> newer;
  const auto older=Access::checkCurvePublicationInterleave(f.native,f.map,100100000000LL,
    [&](const auto& full) {
      ASSERT_TRUE(full.valid);EXPECT_DOUBLE_EQ(full.checked_to_time,full.curve_duration);
      GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
      f.acquire(100.11,.033,.3);f.native.progressAt(f.progress(100.11),100.11);
      newer=Access::checkCurve(f.native,f.map,100110000000LL,true);
      ASSERT_TRUE(newer);ASSERT_TRUE(prefixProof(*newer));ASSERT_GT(newer->sequence,full.sequence);
      EXPECT_TRUE(f.follower.validation(*newer));
    },{});
  ASSERT_TRUE(older&&newer);EXPECT_FALSE(f.follower.validation(*older));
  const auto active=f.native.committedView();ASSERT_TRUE(active&&active->proof);
  EXPECT_EQ(active->proof->sequence,newer->sequence);
  EXPECT_DOUBLE_EQ(active->proof->checked_to_time,newer->checked_to_time);
  EXPECT_TRUE(prefixProof(*active->proof));
}

TEST(ExecutablePrefixNative,CancelRetiresPrefixAndRejectsLateCurveAndDemand) {
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);
  const auto current=tick(f,100.10,.03,.3,2);expectMoving(current);
  auto late=current.demand;++late.sequence;
  EXPECT_FALSE(Access::canceledCopiedCurve(f.native,f.map,100100000000LL));
  unsigned sent=0;f.native.demandAt(late,100100000000LL,[&](const auto&){++sent;});
  EXPECT_EQ(sent,0U);EXPECT_EQ(f.native.committedTrajectory(),-1);
  EXPECT_FALSE(f.native.consumeCommittedCollisionAt(100100000000LL));
}

TEST(ExecutablePrefixNative,CommitDuringCheckUsesCommittedPrefixRuleNotCandidateStop) {
  // Field 2026-11-24 04:40: the follower committed a replacement while SCAN was
  // still checking it as a candidate. An obstacle had just appeared far ahead;
  // the candidate whole-curve rule returned "occupied" and the body got one
  // zero command, then full speed again on the next verdict.
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  expectMoving(tick(f,100.10,.03,.3,2));
  auto replacement=tag(2,{.03,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
  replacement.join_source_stamp=replacement.trajectory.start_time=t::stamp(100.10);
  f.native.candidate(replacement,f.reference,f.heading);ASSERT_TRUE(f.follower.candidate(replacement));
  const auto clear=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(clear);ASSERT_TRUE(clear->valid)<<clear->reason;
  ASSERT_TRUE(f.follower.validation(*clear));
  const auto commit=f.follower.tryCommit(100.10,10.10);ASSERT_TRUE(commit)<<f.follower.candidateReason();
  GridMapTestAccess::voxel(f.map,{1.35,0.,.55},2.);  // Appears after the candidate verdict.
  int calls=0;bool committed=false;
  const auto proof=Access::checkCurveClock(f.native,f.map,[&]{
    if(++calls==2)committed=f.native.localCommitAt(*commit,100100000000LL);
    return 100100000000LL;});
  ASSERT_TRUE(committed);EXPECT_EQ(f.native.committedTrajectory(),2);
  // No candidate-rule stop for the committed curve: that check is inconclusive.
  EXPECT_FALSE(proof&&!proof->valid)<<(proof?proof->reason:std::string());
  // The next check uses the committed rule: keep driving the clear prefix.
  const auto resumed=tick(f,100.15,.045,.3,3);expectMoving(resumed);
  ASSERT_TRUE(resumed.proof);EXPECT_EQ(resumed.proof->trajectory_id,2);
  EXPECT_TRUE(resumed.proof->valid)<<resumed.proof->reason;EXPECT_TRUE(prefixProof(*resumed.proof));
}

TEST(ExecutablePrefixNative,CommitDuringCheckStillStopsForEntryBlock) {
  // Same race, but the obstacle sits at the curve entry beside the body: stop now.
  Integrated f(true,false,{},straightCurve());expectMoving(tick(f,100.05,.015,.3,1));
  expectMoving(tick(f,100.10,.03,.3,2));
  auto replacement=tag(2,{.03,0.,.55},{.3,0.,0.},Eigen::Vector3d::Zero());
  replacement.join_source_stamp=replacement.trajectory.start_time=t::stamp(100.10);
  f.native.candidate(replacement,f.reference,f.heading);ASSERT_TRUE(f.follower.candidate(replacement));
  const auto clear=Access::checkCurve(f.native,f.map,100100000000LL);
  ASSERT_TRUE(clear);ASSERT_TRUE(clear->valid)<<clear->reason;
  ASSERT_TRUE(f.follower.validation(*clear));
  const auto commit=f.follower.tryCommit(100.10,10.10);ASSERT_TRUE(commit)<<f.follower.candidateReason();
  GridMapTestAccess::voxel(f.map,{.30,0.,.55},2.);  // Inside the body box at the entry.
  int calls=0;bool committed=false;
  const auto proof=Access::checkCurveClock(f.native,f.map,[&]{
    if(++calls==2)committed=f.native.localCommitAt(*commit,100100000000LL);
    return 100100000000LL;});
  ASSERT_TRUE(committed);ASSERT_TRUE(proof);
  EXPECT_FALSE(proof->valid);EXPECT_EQ(proof->reason,"occupied");
}

#endif
