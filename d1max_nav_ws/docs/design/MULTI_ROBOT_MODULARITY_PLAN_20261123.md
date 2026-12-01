# Multi-robot modularity: where D1 Max is coupled, and how to separate it

Measured from the source on 2026-11-23 (`nav_ws` at `daa7444`, plus `platform/`).
Goal: adding another robot dog should mean adding a robot bundle and a platform adapter,
not editing planners, estimators or the task layer.

## Layers that already exist

The runtime graph is already layered and talks through typed messages:

| Layer | Component | Upward contract |
|---|---|---|
| Platform (robot-specific) | `d1max_sdk_bridge` (sole SDK writer, in `platform/`, no git) | `SDKExecutionState`, `StopReport`, MC body state |
| State estimation | `d1max_localization` (LIO, map matcher, output) | `NavigationState`, `LocalNavigationState` |
| Perception | `perception_ray_projector`, SCAN grid map | rays, occupancy |
| Global planning | `live_global_planner` (PCT) | `RouteReference` |
| Reference | `continuous_reference_node` | rolling windows |
| Local planning | `scan_planner` (SCAN) | `LocalTrajectoryCommit` |
| Control | `local_follower` | `MotionDemand` / `LocalMotionCommand` (SI body twist) |
| Task | BehaviorTree.CPP navigator | task status |

Two boundaries are already clean:

- **Vendor SDK:** `robot_sdk/sdk_client.hpp` is included by 5 files, all in the bridge. No
  `nav_ws` package includes it.
- **Command:** control outputs an SI body-frame twist with an actuator session. Nothing above
  the bridge speaks D1 SDK units.

## Where D1 Max is still coupled

1. **Names compiled into code.** 183 literal `d1max_loc_*` frame names in 67 source files,
   and about 370 literal `/d1max/...` topic names (`d1max_pct_scan` alone: 107 frames, 173
   topics). Frames and topics cannot be changed, prefixed or run twice without code edits.
2. **Robot facts copied, not derived.** The lidar lever arm `[0.4043, 0, -0.0377]` and the
   SDK-to-tracking yaw `1.56646` appear in 9 places:
   - the robot profile;
   - `entity_self_filter.yaml` and `d1max_entity_model.json`;
   - code defaults in `supervisor.py`, `lio_localizer.py` and `navigation_output.py`;
   - `localization.yaml`, twice.

   The body box (0.93 × 0.30 m) is also repeated in `d1max_scan_planner.yaml` and
   `entity_self_filter.yaml`. SCAN geometry is already projected from the profile at prepare
   (`robot_profile.scan_robot_parameters`); localization extrinsics and the self-filter are not.
3. **One robot path.** Session prepare loads `config/d1max_robot.yaml` by path.
   `load_robot_profile` rejects anything but "D1 Max". The runtime motion profile schema is D1's
   V4 command-response curve.
4. **One monolithic assembler.** `single_floor_session.py` (1,263 lines) knows every package
   and every robot fact.

## Target

```
robots/<model>/
  profile.yaml        official specs, URDF reference, body proxy, sensors + extrinsics,
                      frame prefix, topic namespace, limits
  motion_profile.json actuation model (command-response curve, delays), from calibration
  adapter             platform adapter package name + its parameters
```

- Session prepare reads one robot bundle and projects it into every node's parameters, as
  it already does for SCAN geometry. It refuses to start if any copy disagrees.
- Every node gets frames and topics from parameters, through one small helper per language,
  with today's D1 names as defaults.
- The platform adapter contract is frozen: `MotionDemand` in; execution state, stop evidence
  and body state out. `d1max_sdk_bridge` and the existing mock are its first two
  implementations.

## Stages, each with zero behaviour change for D1 Max

1. **One source of truth for robot facts.**
   - Derive the localization extrinsics and the self-filter lever arms from the profile at
     prepare.
   - Remove robot-fact code defaults: missing configuration becomes an error, not a silent
     D1 value.
   - Add a prepare check that fails on any disagreement.
2. **Frames and topics from configuration.**
   - Add a shared naming contract (frame prefix, topic namespace).
   - Replace literals package by package.
   - Pin with tests that the defaults reproduce today's names exactly.
3. **Platform adapter contract.** Document and test the bridge interface. Let the session pick
   the adapter from the robot bundle, with the mock adapter as the reference implementation.
4. **Split the assembler.** A robot-agnostic session builder, plus a per-robot projection
   module.
5. **Optional renaming** of `d1max_*` packages and namespaces. This is the largest churn and
   the least functional benefit, so it goes last.

Adding a new dog after stages 1–4:
- write its robot bundle;
- write its platform adapter against the frozen contract;
- run the actuation calibration (`actuation_calibration.py --lag`) to produce its motion
  profile;
- run prepare.

Planners, estimators, the follower and the BT do not change.

Each stage needs its own tests, regression comparison and release install. Installation
and field motion still require the operator's authorization.
