# v1.1 release notes (draft, not yet tagged)

v1.1 turns v1.0.1's mission, which completed but stopped 0.18–0.50 m from its stations, into a measured,
supervised and documented system. All changes are in simulation (ROS 2 Humble, Nav2, Gazebo Classic 11). The
release has not been validated on hardware and is not safety-certified.

## Highlights

- **Accurate stops:** station position error at most 0.099–0.127 m (v1.0.1: 0.18–0.50 m), and settled heading
  error about 4°, over six validation missions.
- **No acknowledgement-timeout failures:** Nav2's goal-acknowledgement budget raised from 20 to 200 ms. In
  v1.0.1's diagnostic run 19 failures and Spin/Wait/BackUp recoveries came from it; v1.1 has 0 in six missions.
- **Verified completion:** a station counts only when the robot has settled on fresh odometry and the expected
  marker appears in a camera image captured after settling. Mission success needs a final
  stationary-and-idle check.
- **Faster perception:** a 100° pinhole camera replaces the 182° wide-angle sensor. Frames arrive 6× faster;
  verification follows arrival within 0.1–0.4 s.
- **Headless mode:** `gui:=false use_rviz:=false debug_window:=false`.
- **Orderly shutdown:** project processes exit cleanly. Scripts stop `ros2 launch` correctly.

## Changes by phase

| Phase | Change | Report |
|---|---|---|
| 1 | Station goals converted from the Gazebo world frame to the map frame | `docs/validation/phase1_station_frames/REPORT.md` |
| 2a | Never-observed map cells loaded as unknown (`free_thresh` 0.01); integration test with `nav2_map_server` | `phase2a_map_unknown_space` |
| 2b | New Cartographer map `warehouse_map_v2` from a scripted coverage drive; goals surveyed in the map frame; `allow_unknown: false` | `phase2b_slam_remap` |
| 3 | `default_server_timeout` 200 ms; behaviour-tree global clears keep the static layer; node clock sections | `phase3_timing_sync` |
| 4 | Project camera model `turtlebot3_burger_cam_pinhole` (100° pinhole, 320×240); optional `gui` launch argument | `phase4_perception_performance` |
| 4b | Independent `gui`, `use_rviz` and `debug_window` launch options; structural test against the vendored Nav2 launch | `phase4b_headless_operation` |
| 5 | DWB `PathAlign`/`GoalAlign` `forward_point_distance` 0.325 m; `yaw_goal_tolerance` 0.07 rad | `phase5_motion_control` |
| 6 | Settling before verification, stamped marker evidence (`/warehouse/marker_detections`), final check; signal flag; detector shutdown fix; `scripts/sigdfl_exec.py` | `phase6_mission_verification` |
| 7 | Integrated validation (3 headless + 3 graphical missions); documentation and release preparation | `phase7_integrated_validation` |

## Interface changes

- **New topic:** `/warehouse/marker_detections` (`vision_msgs/Detection2DArray`), one message per processed image,
  carrying the source image's header.
- **Legacy topics kept:** `/warehouse/marker_id` and `/warehouse/marker_detected` still publish, but the mission no
  longer uses them.
- **New dependency:** `ros-humble-vision-msgs` (also installed in CI).
- **New mission-node parameters:** `settle_linear_tolerance` (0.005), `settle_angular_tolerance` (0.01),
  `settle_hold` (0.5), `settle_timeout` (10.0), `marker_max_age` (1.0) and `final_check_timeout` (10.0).
- **Exit code 1** now also means "all tasks succeeded but completion not confirmed" (final check failed).
- **Launch arguments:** `gui`, `use_rviz` and `debug_window` on `warehouse_robot_system_camera.launch.py`, all
  defaulting to true.
- **Robot model:** the simulation now spawns `warehouse_gazebo/models/turtlebot3_burger_cam_pinhole`.

## Validation

- **Missions:** six full missions on the final code, three headless and three graphical: 6/6 completed with exit
  0, 30/30 stations verified, final check passed in all. Details:
  `docs/validation/phase7_integrated_validation/REPORT.md`.
- **Independent CI mission:** full-stack run #10 (id 46186345175) on a 4-core GitHub runner, graphical under Xvfb,
  on the final implementation (`8cd7e3f`; later commits change documentation only):
  - same Nav2 parameter hash as every local run (`cb66b92c…`);
  - 5/5, exit 0, final check passed;
  - RTF 0.835; marker evidence 132–175 ms old;
  - every integration PR (#7–#15) also passed both CI checks before it was merged.
- **Tests** (local and CI are reported separately):

  | Where | Collected | Passed | Failed | Skipped |
  |---|---|---|---|---|
  | Development host (full Humble install) | 108 | 105 | 0 | 3 (copyright, by design) |
  | CI `warehouse-tests` (run #10, verified from the job log) | 108 | 103 | 0 | 5 (copyright, and the two installed-package guards) |

  In CI, the map-server integration test ran and passed (deduced from the skip count; Phase 7 report §6).
- **Controller timing:** inside navigation legs, the controller ran at its configured 10 Hz wall rate. The measured
  mean interval was 66.7–88.0 ms sim across the final missions, from existing bags. This is an observed range,
  not a robustness guarantee. Phase 4b's "RTF ≥ 0.94" statement was an extrapolation from mission-window averages
  and is corrected in that report.

## Known limitations

See the README (Limitations) and the Phase 5–7 reports:

- **Clearance at the south pinch:**
  - All six final missions measured 0.25–0.32 m footprint clearance; two earlier observations with the same
    controller reached 0.21 m, against a 0.25–0.27 m baseline.
  - The controller's obstacle-directed tracking deviation rises with its alignment distance.
  - Six missions do not establish a consistent reduction, and the original clearance criterion is not shown to be
    met.
- **Departure delay:** an occasional DWB delay at the Loading Zone, 2–9 s in 4 of 7 runs with the v1.1
  controller and none in 3 baselines.
  - The recorded DWB evidence shows a near-flat cost landscape. In H2, standing still cost 46.40 against 46.60 for
    the best turn.
  - The cause is not established. The association with the longer alignment distance is plausible but untested.
  - It ended once in a progress-checker abort with an internal restart, and never caused a mission failure.
  - Future work: Nav2's `RotationShimController`.
- No execution-time unknown-space awareness in the controller.
- Software rendering limits RTF and camera rate on the development host.
- **Shutdown depends on the host:**
  - On the development host (Nav2 1.1.18), the Nav2 container is force-killed by launch (−9), and everything is
    down in 10.5–11.3 s.
  - On the CI runner (Nav2 1.1.20), it self-aborted (−6) and everything was down in 4 s.
  - Both are upstream teardown behaviour.
- **Detection envelope:** tested only in each station's approach direction. Observed stops ranged from 0.127 m
  short of the goal (inside the tested region) to 0.053 m past it (short of the failure region). The near-side
  failure region starts at about 0.125 m past the goal, with lateral and heading offsets.
- **CI coverage:** the two installed-package equivalence guards (stock Nav2 behaviour tree, installed TurtleBot3
  camera model) run only on a full local install. They skip in CI, which therefore would not detect upstream drift
  in either.
- **Timing:** controller behaviour is characterised only at measured within-leg intervals of 66.7–88.0 ms sim
  (in-leg RTF 0.66–0.88), measured on the development host. On CI runners it is only calculated (about 84 ms at
  RTF 0.835).

## After v1.1 (maintenance backlog, not part of this release)

1. Install `ros-humble-nav2-bt-navigator` in the CI `warehouse-tests` job, so the stock-BT guard
   (`test_bt_differs_from_stock_only_in_global_clears`) runs in CI.
2. Install `ros-humble-turtlebot3-gazebo` in the same job, so the installed camera-model guard
   (`test_model_differs_from_installed_only_in_camera_sensor`) runs in CI. Expected CI totals afterwards: 105 passed
   and 3 skipped.
3. Make individual test results and skip reasons visible in CI, for example by uploading `build/*/pytest.xml` as an
   artifact. Today the job log shows only the totals.

## Before tagging

1. **Done for PRs #7–#15:** each was merged in order (`docs/release/INTEGRATION_PLAN.md`) with a merge commit,
   with `warehouse-tests` and `gazebo-smoke` green. **Remaining:** merge the Phase 7 PR the same way.
2. Verify CI on the final `main`, then tag `v1.1` on that merge commit and publish this file as the release text.
3. Copy the Windows backups (`C:\Users\user\warehouse_ws_backups\`) to **independent external storage**. They
   currently exist only on the development laptop.
