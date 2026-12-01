# Field bug audit: stutter, obstacle stalls, task failures (2026-11-23)

Goal: stable, smooth, continuous cross-floor navigation. This audit starts from what the
robot actually did in recorded field sessions, then traces each pattern into the code.
Nothing was deployed, restarted or connected to the robot while writing it.

## Method

- Data: the 15 newest Web-launched sessions, 2026-11-04 to 2026-11-12 (84 tasks), from
  `platform/d1max_ros2/map_manager/data/single_floor/sessions/<id>/`.
- Sources: navigator `TaskFlow` events, tracker 1 Hz `ControlTrace` lines, SCAN warnings,
  localization logs.
- Re-run it any time: `python3 nav_ws/tools/diagnostics/field_session_audit.py`
  (sections: `outcomes`, `motion`, `response`, `latency`, `planner`). It is read-only.
- All 15 sessions predate the 2026-11-13 builds. The current default release
  (`5b63125b`) has not been run on the robot yet.

## What happened in the field

| Tasks | Outcome | Reason |
|---:|---|---|
| 34 (40%) | reached goal | `measured_goal_reached` |
| 39 (46%) | failed | `sdk_manual_takeover` (operator took the remote) |
| 5 | failed | `hard_localization_lost` |
| 3 | failed | `superseded_by_new_task` (operator re-issued a goal) |
| 1 each | failed | `sdk_software_emergency_stop`, `reference_delivery_rejected`, `sdk_grant_rejected:fixed_stair_requires_selected_stair_mode` |

What the follower was doing (1 Hz samples, all task time):

| Share of samples | State |
|---:|---|
| 65.0% | following, tracking forward |
| 21.9% | holding zero: `local_collision_state_unavailable` (SCAN verdict on the committed curve is `native_negative`) |
| 3.3% | holding zero: `waiting_fresh_local_map` (older builds' label for the same stall) |

In the 8 s before failed tasks ended, 70.6% of samples were that stall. The takeovers
are the operator reacting to a robot that stopped in front of an obstacle and did not
find a way past it.

## Findings, ranked

### 1. Critical — the robot moves ~1.7× faster than every module assumes

- **Evidence.** Commanded 0.30 m/s → measured body-forward 0.495 m/s (median, n=1084).
  Commanded 0.20 → 0.45 (2.2×). An independent check from logged body positions
  (`acquired_body_xyz` in SCAN logs) gives p50 0.40 m/s, p90 0.49 m/s while moving.
- **Cause.** The writer maps with the SI cap as reference:
  `mode_transition_core.hpp:278` calls `mappedSdkFractions(..., runtime.max_speed, runtime.max_yaw)`,
  so a 0.30 m/s demand is ratio 1.0, which `sdk_input_mapping.hpp:78` (`sdkDemandFractionV4`)
  turns into `planar.maximum_fraction = 0.5` from `config/runtime_motion_profile.json`.
  The SDK's nominal 1 m/s per unit then yields ~0.5 m/s.
- **Effect on other modules.** The planner limits (`manager.max_vel`, `optimization.max_vel`
  = 0.30), the tracker cap, the stopping distance (0.30 m) and the localization correction
  gate (0.10 m step) are all sized for 0.30 m/s. Measured start speeds above the planner
  cap trigger `failed_dynamics` and initial-speed rejections (finding 3). The body runs
  ahead of its curve, so SCAN logs `Formal local reseed ... measured_body_left_local_curve`
  about every 0.5 s.
- **Fix.** Make commanded SI mean measured SI. Measure speed at several SDK fractions on
  the floor, in the mode actually used (stair mode under `fixed_stair`, see finding 9), and
  fit the mapping so measured ≈ commanded. If 0.5 m/s is wanted, raise the planner,
  tracker and stopping limits to it in the same change instead of keeping the hidden gain.
- **Status: needs a low-input calibration run first.** The first attempt (commit
  `71280ef`, a linear map from the fitted gains) is withdrawn from the default. The traces
  hold forward inputs only at 0, 0.315 and 0.5 (yaw at 0, ~0.2 and 0.3), because V4 never
  sent anything in between. Responses there are linear (0.315 → 0.30 m/s, 0.5 → 0.49 m/s),
  but below 0.3 the response is unmeasured; the operator recorded little response below
  0.2 (profile provenance, 2026-10-14). In the closed-loop simulation with that deadband,
  the linear map never gets the robot moving (0.05 m in 50 s). The default is the
  operator V4 map again, unchanged. Two candidates are kept as fixtures:
  `runtime_motion_profile_linear_candidate.json`, and
  `runtime_motion_profile_v4_calibrated_candidate.json` (V4 shape with top inputs
  0.306 / 0.389 from the measured gains). The calibrated V4 runs straight at a physical
  ~0.29 m/s in simulation, but with an 8 cm side offset the follower rejects its commits
  (`curvature_braking_limit_below_current_command`), with the old code and the new code
  alike. It needs more work before it can be selected.

### 1b. Critical — rolling replans throw away acceleration and plan a stop every 4 m

Found while verifying finding 1 in SCAN's closed-loop tests (production GridMap, rebound
optimizer and timing, Native validator and follower; simulated body with the measured
response from `actuation_calibration.py --lag`: forward 0.10 s delay + 0.08 s lag, yaw
0.02 s + 0.08 s).

- **Cause 1: zero start acceleration.** Every formal solve starts at the measured body
  (`scan_replan_fsm.cpp` `setStartStateFromOdomOrCurrentTraj`). `committedBoundary`
  (`execution_validator.hpp`) returns zero acceleration unless the tracker reported one
  for the same odometry sample, which it never does (`local_follower.hpp:54`,
  `trajectory_tracker.cpp:357`).
- **Cause 2: no lag compensation.** The follower requests the curve speed at the measured
  progress. Because the body lags its command, each new curve restarts the request at the
  lagging measured speed. A cubic starting at zero acceleration gains almost nothing in one
  0.1 s solve period. With a linear body response the robot settles near the start-up
  speed: 3.7 m in 50 s at ~0.06 m/s.
- **Cause 3: a planned stop at every window end.** The reference window equals the planning
  horizon (4 m, enforced in `single_floor_session.py`), so every solve targets the window
  end, which was a stop (`local_target_vel_ = 0`). Meeting that stop within the hard
  acceleration limit makes `refineTimingWithFixedBoundary` stretch the whole uniform curve
  (knot interval 0.66 → 0.87 s). The beginning, the only part the body executes, then runs
  at 0.22 m/s. Seeding at the hard caps adds a further minimum 1.08× stretch.
- **Why the field did not show this directly.** V4 turns any demand above ~0.03 m/s into
  ≥ 0.31 input (~0.30 m/s real), so the body ran ahead of every plan (finding 1). That hid
  the stall and produced the stop-go pattern instead.
- **Fix applied.**
  1. SCAN continues the committed curve's planned speed-up into the next solve
     (`committedBoundary`, then `continuationAcceleration` in
     `forward_motion_boundary.hpp`). Only the forward component is carried; nothing
     carries below 0.05 m/s, and braking is not carried. The tracker's endpoint and prefix
     envelopes still own stopping.
  2. The follower reads the curve speed one measured ramp lag ahead (`response_lead_s` =
     delay + time constant from the profile's measurements, 0.18 s). Progress, tangent and
     every cap stay at the measured state.
  3. Only the task's goal is a planned stop. Intermediate window ends carry the cruise
     speed. The follower still brakes to the end of any committed curve until a successor
     is admitted (`tracker_core.hpp:899`).
  4. The seed and the window-end speed use the optimizer's soft targets
     (`optimization.max_vel/max_acc`), so fitted curves do not overshoot the hard cap.
- **Result (simulation).**
  - Linear body with the measured lag, 5 m: before, 3.7 m in 50 s. Each change alone
    reaches 5 m in about 29 s. All together: 19.8 s, cruising steady at 0.28 m/s.
  - Default V4 map with the deadband body: speed stays ~0.47 m/s (V4 forces it), but
    return to the path improves:

    | Start offset | Before | After |
    |---|---:|---:|
    | 8 cm, after 5 m | 4.8 cm (fails the 4 cm check) | 3.8 cm |
    | 8 cm, after 15 m | 4.1 cm | 2.1 cm |
    | 30 cm, after 15 m | 3.5 cm | 0.7 cm |

### 2. Critical — local replanning near obstacles almost never succeeds (main cause of takeovers)

- **Evidence.** In the three newest sessions, `failed_final_collision` is the top SCAN wait
  reason (164, 265 and 207 per session). One 10-minute session also logs 88 "First three
  control points are in obstacles" and 17 "The robot is inside an obstacle". A replayed
  stall (session `bf5944e6`, task `.3`, 30 s then takeover): the committed curve is blocked
  2.8 m ahead, and nearly every replacement fails with spline collision, retiming rejection,
  A* `ret=2`, expiry, or join rejection.
- **Cause (model mismatch).** The rebound optimizer keeps control points `dist0 = 0.28 m`
  from obstacles (`d1max_scan_planner.yaml:150`; a point-distance model). The final check
  (`bspline_optimizer.cpp` → `checkWholeSplineCollision` → `queryOccupancy` →
  `getPlanningInflateOccupancyYawOnly`, `grid_map.h:964`) tests the yaw-aware oriented
  box, 1.03 × 0.40 m in the live session (half-length 0.515 m). Near obstacles and in
  turns, the optimizer converges to curves whose box corners collide. The retry loop
  (`scan_replan_fsm.cpp:2107` `waitForChangedEnvironment`, `:2178`
  `environmentChangedSinceFailure`) re-runs the same deterministic solve on every new lidar
  frame, so the same failure repeats.
- **Fix.** Give the optimizer a body-aware collision term, e.g. penalize the box ends
  (two or three sample points along the heading), or raise the clearance to at least the
  box half-length where the heading meets obstacles. Add diversity to retries: a different
  side seed, lower speed, shorter horizon or backing off, instead of re-solving the same
  problem.

### 3. High — dynamic checks with near-zero tolerance discard near-feasible curves

- **Evidence.** `Initial speed recovery rejected: nominal_speed_exceeds_limit
  nominal_bound=0.300223` (0.2 mm/s over), and `Constrained moving timing rejected:
  interior_refinement_failed refinements=1 v_bound=0.376/0.300`. `failed_dynamics` waits
  run 18–79 per session.
- **Cause.** `initial_motion_limits.hpp:57` allows +1e-6 m/s. The optimizer's speed target
  equals the hard cap with only a soft penalty. `refineTimingWithFixedBoundary`
  (`planner_manager.cpp:844`) gives up when its first interior refit fails.
- **Fix.** Plan to ~90% of the hard cap. Use a relative tolerance (1–2%) in the hard
  check. Fall back to stretching interior knot time when the refit fails.

### 4. High — sensing latency uses most of the 600 ms freshness budget

- **Evidence.** Lidar ray age at collision-check time: front p50 342 ms, p90 482 ms,
  max 622 ms; rear p50 346 ms, max 672 ms (n=1732), against a 600 ms bound. Finished
  candidates are dropped as `candidate_source_expired` (map age 604–632 ms) and
  `candidate_measured_join_rejected` (body moved during a ~300 ms solve).
- **Breakdown (projector `RayProjectionTrace`, 2 newest sessions).** Age is measured from
  each scan's start stamp (`raw.start_ns`):

  | Stage | Median |
  |---|---:|
  | Raw rays arriving at the projector | 194–222 ms (about 100 ms of it is the scan sweep itself) |
  | Projection work | 24 ms (p90 46 ms) |
  | Published projected rays | 242–259 ms |
  | Used in a completed collision check | ~342 ms |

  So roughly 100 ms is the sweep, ~100 ms is the adapter's front/rear pairing plus Zenoh
  transport of full clouds, ~40 ms is projection, and ~80–100 ms is waiting for the 10 Hz
  fusion tick and the next check. The robot-to-host clock uses one estimated offset
  (`input_clock_mode: estimate_shared_epoch`).
- **Fix.** First measure each stage per frame (the LIO side already has
  `LioPipelineTrace`; add the same for rays). Check the clock-offset estimate against a
  known event. Then cut the largest stage, e.g. integrate rays as they arrive instead of on
  a fixed 10 Hz tick.

### 5. High — yaw mapping over-amplifies moderate turn commands (left-right wobble)

| Commanded yaw (rad/s) | n | Measured / commanded |
|---|---:|---:|
| 0.06–0.10 | 225 | 2.09× |
| 0.10–0.20 | 176 | 1.67× |
| 0.20–0.35 | 171 | 1.15× |
| ≥ 0.35 | 211 | 0.83× |

- **Evidence.** Yaw-command sign reversals reach ~1.6 per second, e.g. 225 in a 140 s task
  (`18370f10`, task `.2`) and 177 in 146 s (`61a686c5`, task `.2`).
- **Cause.** `sdkDemandFractionV4` maps demands up to 20% of the 0.5 rad/s cap onto
  0–20% SDK input along a steep smootherstep (about 8× the slope above the knee). On this
  robot, 20% input turns at ~0.24 rad/s. The heading loop (`kp_yaw 0.9`,
  `yaw_damping_gain 0.4`) then overshoots. The tracker's own soft deadband
  (`softTrackingError`, slope ≤ 1) is not the amplifier.
- **Fix.** Refit the yaw curve from measured data so measured ≈ commanded, then retune
  `kp_yaw` and yaw damping. Re-run the `response` section of the audit script to confirm
  the ratios are near 1.
- **Status.** Same as finding 1. Yaw is held only at ~0.2 and 0.3 input; below that the
  traces show weak response (about 0.3 of linear under 0.07). Refit after the low-input
  calibration run.

### 6. High — localization re-seeds itself after 1 s and the task is killed

- **Evidence.** All 5 `hard_localization_lost` tasks. Each is preceded by
  `Fused ICP did not converge` or `Reject fused ICP: xy=0.849m yaw=0.177rad`, then
  `Fused ICP acquisition started`, with no manual initial pose at that time.
- **Cause.** `LioMapState.begin_recovery` (`d1max_localization/lio_fusion.py:151`) fires
  once the last accepted map correction is older than `limits.recovery_after = 1.0 s`.
  `lio_localizer.py:381` then publishes a new seed. `navigation_output.py:522` treats the
  changed seed as `localization_reset` (hard), and the navigator cancels the task. LIO
  odometry stayed continuous and the epoch did not change.
- **Fix.** Treat same-epoch re-acquisition as a pause: hold motion, keep the task and
  route, and resume if the re-acquired alignment agrees with the old one within a small
  bound. Only a real disagreement should end the task. Also give ICP longer than 1 s
  before re-seeding; LIO drift over a few seconds is small.

### 7. High — no recovery behavior; a stuck task waits until the operator intervenes

- **Evidence.** No task ended because the planner gave up; 39 takeovers and 3 re-issued
  goals instead.
- **Cause.** `navigate_with_global_relocalization.xml` computes the route once, then follows
  and verifies. `keep_committed_route_on_local_failure: true` (`navigation_runtime.yaml`)
  disables the input-wait timeout (`engine.cpp:98`) and the execution recovery timeout
  (`task_execution_authority.hpp:196`). Nothing ever backs up, rotates, clears stale
  occupancy, or recomputes the global route around a blocked segment.
- **Fix.** Add bounded recovery to the tree after N seconds blocked: back off along the
  traversed path, rotate in place, clear stale occupancy around the body, then recompute
  the global route with the blocked segment penalized. End with a clean failure and a
  reason if all of that fails.

### 8. High — cross-floor: stairs trigger false collisions and impossible detours

- **Evidence.** 13 tasks to the stair area or upper floor; 4 succeeded.
  - At the stair base: `failed_reference_search` ×121 (`17750573` task `.12`), ×98
    (`61a686c5` task `.2`).
  - On the lower flight (body z ≈ 0.6 m): blocked-curve witnesses 0.1 m below the body
    center ×102 (`18370f10` task `.3`). That is the body box striking the next tread.
  - Mid-stair (z ≈ 1.7–2.2 m): `waiting_side_target` ×124 (`61a686c5` task `.3`).
- **Cause.** The side-target detour tries lateral offsets of 0.45–1.25 m
  (`visible_reference_target.hpp:193`), which leave a ~1 m staircase. The body box and
  stair-tread contact still produce occupied verdicts on the flight.
  `collision_reference.hpp:306` fails the reference search near the stair entrance.
- **Fix.** On stair segments, disable side detours and judge contact against the stair
  model's tread geometry. Report "blocked on stairs" as a hold for the operator, not as an
  obstacle to steer around.

### 9. Medium — `fixed_stair` runs every task in stair mode with general-mode calibration

- **Evidence.** One task rejected with `sdk_grant_rejected:fixed_stair_requires_selected_stair_mode`.
  The writer requires stair mode for the whole task (`mode_transition_core.hpp:208`) and
  reuses the general mapping (`execution_stair_runtime_parameter_source: general_runtime_reuse`).
- **Fix.** Calibrate the mapping in stair mode (finding 1), or switch modes per segment.
  Make the grant wait with a clear prompt instead of failing the task.

### 10. Medium — the collision box is narrower than the robot

- **Evidence.** `d1max_scan_planner/config/d1max_robot.yaml` lists the standing width as
  0.48 m. The planning box is 0.30 m + 2 × 0.05 m clearance = 0.40 m.
- **Fix.** Measure the real envelope including legs and wheels, and size the box from it.
  This makes planning stricter in narrow passages, so do it together with findings 2–3.

### 11. Low — SCAN rejects body odometry continuously, cause not identifiable from logs

- **Evidence.** `Reject body odometry ...` is logged at its 2 s throttle limit, 72 times per
  session.
- **Correction.** The first version of this report blamed duplicate publishing. That was
  wrong: `continuous_reference_node.py:695` republishes the global stream's odometry only
  when `local_state_enabled` is off, and live sessions run with it on.
- **Cause.** Unknown. The message lumped four conditions together: wrong frame, a stamp not
  newer than the last accepted one, stale, or future (`trajectory_collision.hpp:52`).
- **Fix applied.** SCAN now logs which condition failed, plus the sample's age and how far
  it lags the last accepted sample. The acceptance rule itself is unchanged. The next field
  run will show the real cause.

### 12. Low — constant re-splicing

- **Evidence.** 711–1923 `EXEC_TRAJ → REPLAN_TRAJ` transitions per session
  (`fsm.max_replan_interval: 0.05`), plus the reseeds from finding 1.
- **Fix.** Revisit after findings 1–3. Fewer forced reseeds should reduce it on its own.

## Field test 2026-11-23 on release `24eab119`

Session `000fb197` (3 tasks). Operator report: motion much smoother than before. Remaining
problem: in cluttered scenes the robot drives straight up to an obstacle, waits for a
trajectory, and then cannot plan around it.

| Task | Result | Notes |
|---|---|---|
| 30.1 | goal reached, 30.7 s | |
| 30.2 | goal reached, 34.0 s | one 5.8 s stall with the body 0.1–0.2 m from an obstacle |
| 30.3 | operator takeover, 32.1 s | 20 s stall at an obstacle |

### What happened in task 30.3 (SCAN log, collision witnesses, voxel trace)

1. **t ≈ 5 s.** The committed curve is found blocked 3.1 m ahead by a single occupied voxel
   (2154 free, 1 occupied). SCAN keeps following the clear prefix and replans.
2. **t ≈ 6.9–11 s.** Detour solves take 40–140 ms (normal solves 10–15 ms). They fail the
   final box check ("Full spline collision"), or A* exhausts its search space. Meanwhile the
   follower drives to the end of the clear prefix.
3. **t ≈ 11 s.** The robot stops at (−0.60, −5.41). Its own box is clear, but the next curve
   pose, 3 cm ahead and turned 8°, already hits two occupied voxels about 6 cm past the front
   edge, 0.4–0.5 m above the floor: the edge of a table, seat or box. The prefix end is by
   construction where the planning box first touches the obstacle, so the robot always parks
   touching it.
4. **t ≈ 12–32 s.** Every solve hits the 400 ms deadline (`solve_deadline_exceeded` ×30). A
   curve whose first knot interval collides is rejected outright ("First three control points
   are in obstacles"). Four voxels at the nose stay occupied at saturated odds with zero hit
   and zero miss votes for 20 s: they sit in the sensors' near blind zone, so they can never
   be re-observed or cleared, even if the obstacle moves.

Task 30.2's stall has the same signature: the body stopped 0.1–0.2 m short, then the obstacle
cleared and the task continued.

### Fix applied: stop short of a blocked-ahead obstacle (follower standoff)

- **Behavior.** On a blocked-ahead prefix (`occupied_ahead_replanning`), the follower's smooth,
  jerk-limited stop now aims `collision_prefix_standoff_m` short of the prefix end. The hard
  prefix cap and SCAN's verdicts are unchanged.
- **Late detection.** If the obstacle is seen too late to stop there smoothly, the follower
  stops with the normal conditioned deceleration, still inside the proven prefix.
- **Waiting at the standoff.** It is the same `collision_prefix_waiting_replan` hold, so
  SCAN's `measured_collision_prefix_finished` replan request still fires.
- **Value.** The standoff is SCAN's own optimizer clearance `optimization.dist0` (0.28 m),
  passed by the session; the session verifies they stay equal. Zero restores the old behavior.
- **Why it addresses both complaints.** The robot keeps room for a replacement curve to start
  and turn. The obstacle stays outside the near blind zone, where observed voxels clear in
  about 3 misses (≈0.3 s at 10 Hz) once it leaves.
- **Tests.**
  - Tracker: approach, hold and resume, and late detection, with every step jerk- and
    acceleration-bounded.
  - SCAN integration (real validator, prefix proofs and follower): the body holds at
    x = 0.602 m against a prefix end of 0.882 m, exactly 0.28 m back, versus 0.881 m without
    the standoff.

**Installed 2026-11-23 (authorized).**
- The release is resealed as manifest
  `4e77195c3b61f2a5902205ccb04391523d3d3beb7b86de70de59e929e6dd8596` (was `24eab119…`). The CLI
  selector and the Web activation select it.
- Changed: `local_follower` and `trajectory_tracker`, rebuilt against the release; the session
  module; the SCAN yaml comment; the installed tracker header; the source snapshot. 13 files,
  all replacements. `scan_planner_node` compiles no tracker header and was not rebuilt.
- The SDK connection stayed up during the install: no file it loaded changed, and its process
  identity was checked unchanged throughout.
- Checks:
  - Tracker regression 12/12 from that build.
  - Every manifest change is in the plan or the regenerated preflight.
  - `navigation_entry.sh --check-release`, Web admission (default and execution) and the
    readiness probe pass, as do the 140 release-tooling tests.
  - A dry live `prepare --seal` yields `collision_prefix_standoff_m: 0.28`.
- Evidence and backups: `experiments/prefix_standoff_20261123/`. Roll back with navigation
  stopped: `python3 experiments/prefix_standoff_20261123/release_update.py rollback`.

### Other observations from this session

- **One-tick zero commands at curve hand-overs.** Four in task 30.2. At the tick a new
  curve is committed, its first verdict is "occupied" (from a single voxel) and the next one,
  50 ms later, is clear. The follower must stop on any completed negative verdict, so the
  verdict flicker becomes a 50 ms zero command. Not yet changed: the fix is in how the
  validator delivers candidate-time verdicts after commit, or in filtering isolated single
  voxels. Both change collision-evidence semantics and need your decision.
- **Single-voxel blocking.** Several blocking verdicts rest on one occupied voxel. A
  speckle filter, ignoring an isolated occupied voxel with no occupied neighbor, would remove
  most false blocks, but it lowers sensitivity to genuinely tiny objects. Your decision.
- **Detour planning (finding 2) is still the main gap.** With the standoff the robot parks
  where planning is possible, but the optimizer's point clearance vs the box check still
  rejects many detours. It needs a map snapshot at each failure to reproduce offline.
- **Localization held.** One acquisition at start, no re-seed. 27 ICP non-convergences, 5 of
  them during the stall, were all bridged by the 4 s grace.
- **Finding 11 resolved.** All odometry rejections are `not_newer_than_accepted` with
  `behind_accepted_ms=0.0`: exact duplicate samples, harmless.
- **Sensing age while following.** Front/rear rays p50 305 ms (was 342 ms), checks 8 ms.
- **Speed.** Measured/commanded is still 1.65 at 0.30 m/s (V4, unchanged by design). Yaw
  reversals: 17, 28 and 11 per task.

## Field test 2026-11-23 22:06 on release `4e77195c` (session `e89adc36`)

Operator report: motion and the stand-off are better. RViz stopped drawing the robot and
said "waiting for localization" (等待定位) while the robot kept navigating.

### What happened

| Time | Event (source) |
|---|---|
| 22:10:33 | Task to the upper floor (goal z = 3.13) starts following (navigator.log) |
| 22:11:57.05 | Last map-aligned output. The reference node's map-correction age grows from 0.17 s to 26 s; RViz starts dropping odom-frame data for lack of `map->odom` (reference.log, RViz log) |
| 22:11:57–22:12:23 | The robot keeps following on odometry and reaches the goal (`goal_position_settling` at 22:12:19, tracker.log) |
| 22:12:23 | Manual takeover (`sdk_manual`), then manual walking |
| 22:13:21, 22:13:25 | Matcher rejects tracking corrections as 3D jumps: z 0.61 / 0.43 m, tilt 0.18 / 0.24 rad |
| 22:13:28 | Automatic re-acquisition at (-4.74, 42.56, 3.20). Every candidate for 3 minutes is rejected: z off by 2.6–3.4 m |
| 22:16:23–22:16:42 | Three manual initial poses on the lower floor; the last one locks |

### Cause

1. **The map-aligned output shut and did not come back under the same seed.** Map matching
   kept being accepted until about 22:13:24: the automatic re-acquisition needs a correction
   4–15 s old, so the last one is at least 22:13:13. So the shut-off at 22:11:57 was not
   matching failing. It was the private EKF output tripping a consistency gate
   (`global_correction_jump`, `global_alignment_error` or `global_correction_diverged`) or
   stalling. A tripped gate latched until a new seed (`begin_reset` returned `None` for the
   same seed), so only the re-acquisition at 22:13:28 or a manual pose could clear it.
   No status history is recorded, so which of the three gates tripped cannot be read back.
2. **Every display hangs on that output; motion does not.** The RViz body marker, `map->odom`
   TF, the RViz panel's "localized" stage and the Web label all need the paired map output.
   The route follower and SCAN run on local odometry with the last map anchor held, and
   nothing bounds how long. Hence "waiting for localization" while the robot moved.
3. **The upper floor at the stair top is barely in the localization map.** Within 3 m of
   (-4.7, 42.6): about 18,000 points at lower-floor height, about 2,300 between 2 and 6 m.
   GICP there is weakly constrained and slides toward the lower floor. That explains the bad
   tracking corrections and why upstairs re-acquisition never succeeded.

### Fixed and installed (authorized, 2026-11-23 23:39)

Installed into the default release, resealed as manifest
`bb97bacc7f927a4a5ae68e9d3dd637796d6f762ed0f069be726e3ace93f52968` (was `4e77195c…`); the CLI
selector and the Web activation select it.
- **What changed:**
  - Release: 16 entries. That is 6 Python modules (installed copy plus source-snapshot copy
    each), 3 test files and this report. No binary, motion profile or SDK-loaded file changed.
  - Web: 2 files in `platform/` (label and test). The running Web service loads them only
    when it next restarts.
  - Nothing was started, stopped or restarted. The SDK monitor (pid 997193) stayed connected.
- **Checks:**
  - The installer's own verification, before and after pinning.
  - `navigation_entry.sh --check-release`: 10,099 files.
  - Web admission (default and execution) and the Web release probe: ready.
  - The 140 release-tooling tests.
  - A dry live `prepare --seal` from the installed release: its localization config passes
    the new limit checks, and the session imports the new modules.
- **Roll back, with navigation stopped:**
  `python3 experiments/map_alignment_hold_20261123/release_update.py rollback`. This also
  restores the 2 Web files.

What the fix does:

- **The private EKF rebuilds itself under the same seed** (`estimation/navigation.py`). A
  consistency fault still fails closed at once. If it persists, or the EKF has produced
  nothing for 1 s, and the matcher has since verified at least 3 corrections in 1 s that agree
  within the existing correction-step bound (0.10 m, 0.08 rad), the EKF is re-seeded from the
  verified contract through the existing `SetPose` path. Rebuilds are at most every 3 s,
  logged as `GlobalOutputHeal`, and reported in the navigation status. When the rebuilt pose
  is within half the divergence bound, output blends from the last real pose.
- **RViz keeps showing the robot that is actually moving** (`navigation_output.py`, the view).
  While the paired output is paused under the same epoch and seed, the existing display-only
  pose-continuity channel carries real local odometry composed with the last real map
  alignment (`quality: map_alignment_held`, with hold age and reason) and the matching
  `map->odom` TF. RViz draws the body with an amber outline, and the panel says
  "地图对齐保持 · 里程计 (map alignment held · odometry), N s". It is never a valid compact
  pose, typed state, EKF input or permission. A new seed, a local fault or 300 s withdraws it.
- **Web label** (staged, not applied, because `platform/` is live code without git):
  `experiments/map_alignment_hold_20261123/web/web_display_hold.patch`.
- Tests: 12 new localization tests (454 pass) and 14 new view tests. `d1max_pct_scan`:
  4173 pass, with the same 8 failures and 3 errors as before the change. Web: 19 pass with
  the patch.

### Open, needs a decision or data

- **Map the upper floor near the stairs again.** No code change makes ICP reliable where the
  map has almost no points.
- **Bound navigation on a held alignment.** Today the follower may run on odometry
  indefinitely under the same seed. A bound (time or distance) belongs in
  `navigation_runtime.yaml` and the BT, which would pause and resume.
- **Floor-aware re-acquisition.** Constrain candidates to the current floor slab instead of
  only rejecting 3 m jumps.

## Field test 2026-11-24 01:44 on release `bb97bacc` (session `11c53da6`)

### Task failure: sensor stream gap after a WiFi roam

The task to (-23.7, 45.43) failed at 01:49:43 with `hard_localization_lost`.
- **What happened:** the PC roamed to another access point at 01:49:37. At 01:49:43 the IMU
  stream stopped for about 0.6 s and the lidar adapter rejected stale scans. LIO declared
  "Unrecoverable IMU coverage" and reset its local epoch. A second reset followed at 01:49:57.
- **Why it matters:** all robot data reaches the PC over campus WiFi, which roamed 4 times in
  10 minutes. It also goes through the Clash Verge TUN proxy:
  `ip route get 192.168.168.100` → `dev Meta`.
- **Fix:** this is an infrastructure problem, not a navigation-code one. Give the PC a direct,
  non-roaming link to the robot, and exclude `192.168.168.0/24` from the proxy.

### Late detours: the route window was shorter than SCAN's target search

The operator reported that the dog walked close to obstacles before swerving sharply.
- **The obstacles were new.** 76% of the 875 blocking voxels are more than 0.5 m from any
  mapped structure above the floor (3D check). The global route cannot know about them; this
  is local planning.
- **Detection came late.** The committed curve was first flagged blocked only 0.6-2.9 m
  ahead. One episode stood 0.23 m from the obstacle for 6 s.
- **The turns were sharp.** Detour curvature reached 2-9 1/m (radius 0.11-0.8 m), against a
  preferred radius of 1.0 m.
- **Cause.** `single_floor_session.prepare` set the reference window to exactly
  `fsm.planning_horizon` (4 m). In practice the window reached a median 3.66 m ahead (p10
  3.15 m). SCAN's target search needs the horizon, plus `reference_target_forward_margin` to
  jump past a blocked point, plus `exit_margin`. It never had that route: 284 targets were
  pulled in front of obstacles, and none was placed past one (0 `reference_target_forward`).
- **Second factor, not yet changed.** 42 detour candidates failed the final box check
  (`failed_final_collision`), because the optimizer clears only the centreline (`dist0`
  0.28 m), not the box corners.

**Fix (source):** the window is now derived from SCAN's own settings: horizon + look-past
margin + exit margin + rolling refresh lag (policy step + speed cap × (interval +
freshness)). That is 5.72 m today, bounded by half the sliding map. The transport bound moves
from 4 to 8 m. SCAN itself is unchanged; its existing test
`HorizonObstacleUsesForwardExitAndVerifiedSideDetour` covers the behaviour this enables.

## Field test 2026-11-24 02:37 on release `dc2c01c9` (session `55adff2a`)

The floor tasks worked and detours started earlier (63 targets placed past a blocked point, up
from 0). Three cross-floor goals (02:40:45, 02:41:28, 02:42:04) never moved. The follower
waited for a local trajectory until the operator cancelled each one.

**Cause: a regression from the 5.72 m window.** With the fixed-stair policy, a window looks
through the portal once stair terrain is within its length. At 5.72 m, the resting dog, about
5 m from the first step, received a window that ended 0.7 m onto the stairs. Its SCAN target
(4 m) was still on the floor. That regime never occurred with the 4 m window, and stair-mode
solves there took a median 272 ms (82 solves). With the 4 m window (session `e89adc36`) they
took a median 65 ms, both at rest and moving. All 72 candidates were dropped as
`candidate_adoption_budget_exhausted`. The dog stood still (3.7 mm movement), so every retry
repeated the same slow solve. Floor solves were unchanged (19 ms).

**Why not simply shrink the window near stairs.** SCAN's `rollingReferenceExtension` accepts a
refresh as a rolling update only if its end extends the previous window by more than 2 cm. A
window that drops from 5.72 m to 4 m would arrive as a replacement, not a rolling update.

**Fix (source):** the part of the window past SCAN's horizon is granted over general terrain only
(`ContinuousReference.window(..., solver_horizon_m=4)`):
- Stair terrain enters the window exactly when it comes within 4 m. From there on, and on the
  stairs, the window is identical to the 4 m release that climbed without problems.
- Between 4 m and 7.44 m before the stairs, the window tapers from 5.72 m to 4 m. Its end
  advances at half the measured progress, so every refresh still extends the previous one.
- On the upper floor the full 5.72 m returns.

`test_reference_window_taper.py` walks a dog up a staircase. It fails on the installed release
(stairs in a floor-target window) and on an abrupt shrink (window end retreats), and passes
with the taper.

**Still open (not changed here).** Stair-mode solves are slow even with 4 m windows (median
65 ms, p90 206 ms, up to 396 ms). In `e89adc36`, 11 stair candidates were dropped for
running out of adoption budget. A stop next to the stairs is therefore still the weakest point.
Explaining that cost needs SCAN profiling, not another window rule.

## Field test 2026-11-24 04:39 on release `0e7bac6b` (session `0ce12862`)

The cross-floor start works: the window tapered 5.72 → 4.58 → 4 m before the stairs and the
dog climbed both flights. Three goals then stopped on the stairs. The operator reports no
external obstacles; the dog sees its own body (self-echoes), mostly while descending.
- **Self-echoes (not changed here, operator's decision pending).** 871 stair-time body-box hits
  across 8 sessions all lie in a thin layer under the torso (0.10–0.30 m below the body origin),
  78% nose-down. The self-filter uses a fixed standing pose and lists stairs, crouch and leg
  motion as unsupported. They caused the goal 2/3 stalls and most one-cycle stops on stairs
  (SCAN `occupied` in the entry or reverse-margin phase).
- **Start-heading deadlock (fixed).** At the top of the stairs (goal 1) the resting dog was 16°
  off the new curve's direction. Align-then-forward first turns in place to that direction;
  the turn swept the box into an occupied cell although the dog's real pose was clear. Every
  candidate failed at t=0, so SCAN waited for the environment to change. Fix:
  `measuredHeadingStart` — when the in-place turn toward the route is blocked but the measured
  pose is clear, the curve starts along the measured heading (a few cm/s, inside the 0.05 m/s
  join tolerance); the whole-curve query still checks every pose.
- **Handover one-cycle stop (fixed).** On floors, a replacement curve was committed by the
  follower while SCAN was still checking it under the candidate whole-curve rule. A far
  obstacle had just appeared; that check returned `occupied`, the follower sent one zero
  command (0.3 → 0 → 0.3 m/s in 100 ms). Fix: such a check publishes no verdict (the last
  completed state stands) when the only block is in the forward curve; the next cycle applies
  the committed-curve prefix rule. Entry and reverse-margin blocks still stop at once. Each
  first negative verdict of a committed curve is now logged with the failing prefix condition
  (`ExecutionProofCommit … prefix_block=`).
- **Stair drift (measurement added).** The dog was roughly 0.27 m right of the route during the
  descent (estimated from one target point). No log recorded the offset; soft clearance barely
  ran on stairs (7 calls), so it is not the cause. The reference window trace now records the
  signed cross-track offset (`cross_track_m`, + left) and the current segment.

## Already changed in the current release (not field-tested)

`local_follower.hpp:761` lets the tracker keep driving along the clear part of a curve when
SCAN reports `occupied_ahead_replanning`. This should remove early stops when the obstacle
is far ahead. Unless findings 2–4 are fixed, the stall moves to the end of that clear part.

## Fix status

Applied in source (branch `chore/project-layout-20260928`). None of it is in the default
release or tested on the robot yet.

| Finding | Status | Change |
|---|---|---|
| 1. Speed ~1.7× the planned speed | **Open, needs calibration run** | Linear map (`71280ef`) withdrawn from the default: low-input response unmeasured, operator reports a deadband. V4 default restored; linear and calibrated-V4 candidates kept as fixtures. |
| 1b. Replans erase acceleration, plan a stop every 4 m | **Fixed in source** | Planned speed-up carried into each solve, follower lead from measured lag, cruise speed at intermediate window ends, seed at soft targets. |
| 5. Yaw over-amplification | **Open, needs calibration run** | As finding 1. |
| 3. Near-zero dynamic tolerances | **Mitigated** | Optimizer aims at 90% of the hard caps (`planning_dynamics_ratio`, commit `9fd3ccd`); seed and window-end speeds now use those targets too. |
| 6. Re-seed after 1 s kills the task | **Mitigated** | 4 s of LIO-only tracking before re-acquisition (`limits.recovery_after`). Commit `aadc1a0`. |
| 11. Odometry rejections | **Diagnosable** | SCAN logs the failing condition and sample age. |
| 2, 4, 7, 8, 9, 10, 12 | Open | See below. |

How each fix was derived, so it can be redone rather than copied:

- Scales and lag: `tools/diagnostics/actuation_calibration.py --lag` on the SDK writer's
  own traces. Re-run it after any change of gait mode, payload or SDK version. It prints the
  held input range; anything below that range is extrapolated, not measured.
- Closed-loop check: SCAN's `test_measured_start_rolling` with
  `D1MAX_EXP_LEGACY=1` reproduces the old rolling behavior under the same simulated body,
  and `D1MAX_ROLLING_PROFILE=<fixture>` runs a candidate speed map.
- Effect check: `tools/diagnostics/field_session_audit.py response latency planner` on the
  next sessions. Expected: measured/commanded near 1.0 for both axes, far fewer
  `failed_dynamics` waits, fewer yaw reversals.
- Tests:
  - SCAN: `test_rolling_follower_native` 5/5 and `test_measured_start_rolling` 2/2 pass.
    The strict path-return case failed before these changes. The source-wiring tests fail
    exactly as at the snapshot commit (`final_endpoint_reseed_wiring`,
    `preview_connection_reseed`, `visual_diagnostics`, all for reasons unrelated to this
    work).
  - Python: the same 8 Python tests fail before and after these changes (for example
    `test_tracking_profile.py` still pins `yaw_gain 1.2` while the config has 0.90).
    `test_global_route_scope` is one of them; it only runs where the recorded planning
    artifact exists. 55 localization tests refuse to run outside the isolated ROS runner.
  - Run Python suites with `pytest -p no:launch_ros -p no:launch_testing`; with ROS's
    launch plugins loaded, directory collection silently finds nothing.

## Why the open items are not changed yet

- **2. Optimizer vs body box.** The fix is a body-aware collision term in the rebound
  optimizer (penalize the box ends along the heading), and an escape rule when the start
  pose sits inside the clearance padding (`bspline_optimizer.cpp:1271` gives up
  immediately). Both change what the planner accepts near obstacles. Do them against a
  replay harness built from recorded GridMap snapshots of real failures. Changing them blind
  could make planning worse, not better.
- **7. Recovery.** A timeout that fails the task would reverse the 2026-10-14 decision that a
  local failure keeps the task and route (`AGENTS.md`). Real recovery means active maneuvers:
  back off along the traversed path, rotate in place, or recompute the route around a
  blocked segment. Those need planner support and a decision on the wanted behavior.
- **4. Latency.** Measure each stage on the live system first. Candidates are a 20 Hz fusion
  tick (`grid_map.integration_rate_hz`, CPU permitting) and sending smaller clouds over Zenoh.
- **8, 9. Stairs.** Needs stair-tread contact data, and a speed/yaw calibration made in stair
  mode, because `fixed_stair` keeps the robot in stair mode for whole tasks.
- **10. Box width.** Measure the real envelope including legs and wheels before changing the
  0.30 m box. A wider box makes planning stricter, so do it after finding 2.
- **12. Re-splicing churn.** Re-measure after the speed fix; many reseeds came from the
  overspeed.

## Next step: measure, then fix the next layer

1. **Done 2026-11-23 (authorized).** The fixes are installed in the default release,
   resealed as manifest `24eab1197805d75d3f646533138737cee61dc9257b761e889dce9abcf989ccd6`
   (was `5b63125b…`). The CLI selector and the Web activation, including its motion-profile
   pin, select it. Evidence, plan and backups are in
   `experiments/rolling_continuity_20261123/`.
   - What changed: `scan_planner_node`, `local_follower` and `trajectory_tracker`, rebuilt
     against the release's own dependencies; 5 Python/config files; 4 installed headers; the
     source snapshot. The SDK writer and its V4 speed map are unchanged. No service was
     started, stopped or restarted, and the SDK was not connected.
   - Checks:
     - Regression suites from that build: tracker 12/12, SCAN 52/55 (the 3 failures are the
       same as at the snapshot commit).
     - Every manifest change is in the plan or the regenerated preflight.
     - `navigation_entry.sh --check-release`, the Web readiness probe (selected and
       configured: ready) and the 140 release-tooling tests all pass.
     - A dry live `prepare --seal` from the installed code yields follower
       `response_lead_s: 0.18` with V4 shaping on, and SCAN `optimization.max_vel: 0.27`.
   - Roll back, with navigation stopped: `python3 experiments/rolling_continuity_20261123/release_update.py rollback`.
2. Run an attended field test with the e-stop in hand: flat corridor, a static obstacle,
   then the stairs. Expect the same ~0.47 m/s top speed as before (V4). Look for smoother
   speed changes, fewer stop-go cycles and closer path following. `Reject body odometry`
   log lines now name their cause.
3. Low-input calibration run, also attended and also only with your authorization: hold
   forward inputs from 0.05 to 0.30 in 0.05 steps (about 3 s each, stop between), and yaw
   from 0.03 to 0.30, on flat ground in the mode used for tasks. Then
   `actuation_calibration.py --lag` measures the deadband this report could not. That
   decides finding 1: linear map, calibrated V4, or V4 with the planner and stopping
   limits raised to the real 0.49 m/s.
4. Re-run both diagnostic tools on the new sessions and compare with this report.
5. Fix the next layer (findings 2, then 7) against what that run shows.
