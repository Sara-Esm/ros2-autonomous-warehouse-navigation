# Autonomous Warehouse Inspection Robot

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-2B6CB0)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-F58113)
![OpenCV ArUco](https://img.shields.io/badge/OpenCV-ArUco-0F766E?logo=opencv&logoColor=white)
![Simulation](https://img.shields.io/badge/platform-simulation-6C757D)

A simulated TurtleBot3 navigates a five-step warehouse inspection mission: it visits four stations, then returns to its home station. A custom mission supervisor verifies each station using fresh, timestamped ArUco detections after the robot has settled, rather than relying on Nav2 goal success alone.

| **5/5 mission steps succeeded** | **207 automated tests** |
|:---:|:---:|
| 0 navigation failures · 0 retries | 202 passed · 5 skipped · 0 failures · 0 errors |

[Verified in GitHub Actions](https://github.com/Sara-Esm/ros2-autonomous-warehouse-navigation/actions/runs/47562785155) · Zero navigation failures or retries · Final stationary and Nav2-idle check passed · Exit code 0

<!-- DEMO VIDEO: insert the current-implementation demonstration video here. -->

**Engineering focus:** autonomous mission supervision, timestamped perception, map-frame station goals, Nav2 integration and automated validation.

[Architecture](#system-architecture) · [Mission & map](#autonomous-mission-and-station-verification) · [Engineering contributions](#engineering-contributions) · [Technical challenges](#technical-challenges-and-solutions) · [Quick start](#installation-and-execution)

> **Scope.** Simulation only; not validated on hardware or safety-certified. Station verification identifies a marker ID, not physical docking, charging or inventory scanning.

## System architecture

<p align="center">
  <img src="docs/figures/architecture_overview.svg" width="760" alt="Gazebo TurtleBot3 sends LiDAR scans and odometry to AMCL and scans to Nav2; Cartographer supplies the saved map offline; Nav2 returns velocity commands. Camera images go to the custom ArUco detector, which publishes stamped detections to the custom mission supervisor. The supervisor commands NavigateToPose and monitors Nav2 lifecycle, action status and odometry. RViz displays localization.">
</p>

**Orange-bordered nodes:** the custom ArUco station detector and warehouse mission supervisor. Cartographer builds the map offline; AMCL localizes at runtime. The other blocks are existing frameworks.

<details>
<summary><strong>Interfaces, timing and package layout</strong></summary>

- **Command channel.** The `NavigateToPose` action is the supervisor's only command channel. It never publishes velocity commands.
- **Supervision.** The supervisor reads, without commanding, the lifecycle state of `bt_navigator`, the status topics of eight Nav2 action servers, and odometry.
- **Velocity commands.** Inside Nav2, the controller's output passes through `velocity_smoother`, and `behavior_server` publishes recovery motions on `/cmd_vel` directly.
- **Time and frames.** Nav2, AMCL, `robot_state_publisher`, the detector, the supervisor and RViz run with `use_sim_time` on Gazebo's `/clock`. The camera has no TF frame; verification uses marker IDs only.

| Package | Contents | Origin |
|---|---|---|
| `warehouse_bringup` | Mission supervisor, Nav2 supervision helpers, station table, launch files, map, behavior tree, tests | this project |
| `warehouse_perception` | ArUco station detector (DICT_5X5_50), one stamped `vision_msgs/Detection2DArray` per processed image | this project |
| `warehouse_gazebo` | Warehouse world, ArUco marker models and generator, pinhole camera robot model | this project, world composed from AWS models |
| `src/turtlebot3` | Vendored ROBOTIS TurtleBot3 packages, including the project's tuned `burger_cam` Nav2 parameters | upstream, parameters tuned here |

</details>

[Detailed architecture](docs/ARCHITECTURE.md) · [Figure generator](docs/figures/architecture_overview.py)

## Autonomous mission and station verification

<p align="center">
  <img src="docs/figures/map_v2_overview.png" width="440" alt="Actual warehouse occupancy map with four surveyed station goals, heading arrows, blue spawn star, floor markings and mission-order labels. White is known-free, black occupied, grey unknown.">
</p>

*Actual occupancy map (`warehouse_map_v2`, 0.05 m cells). Orange arrows indicate surveyed station goals and headings. The blue star is the Gazebo spawn pose. Faint floor markings are drawn for orientation only; navigation does not use them.*

The start pose and the floor markings are Gazebo world coordinates drawn without a transform, so the overlay is approximate: an evaluation-only rigid fit puts the map and world frames within about 0.71° and 4 cm of each other ([frame-alignment report](docs/validation/phase2b_slam_remap/REPORT.md)). All station goals lie on known-free cells, and the global planner does not plan through unknown cells. [Figure generator](docs/figures/map_v2_overview.py).

**Mission logic:** Readiness → Navigate → Settle → Verify → Next station → Final check.

<details>
<summary><strong>Station coordinates, verification rules and exit codes</strong></summary>

| Step | Station (as logged) | Map-frame goal (x, y, heading) | Marker ID |
|---|---|---|---|
| 1 | Home Charging Dock | (−3.543, 9.296, 90.59°) | 0 |
| 2 | Loading Zone | (1.933, 9.220, 88.93°) | 1 |
| 3 | Inventory Scan Station | (1.693, −8.985, −90.30°) | 2 |
| 4 | Dispatch Zone | (−3.704, −9.282, −91.24°) | 3 |
| 5 | Return to Home Charging Dock | same as step 1 | 0 |

The robot spawns at the Gazebo origin. The mission ends at the Home Charging Dock station, not at the spawn position. Each marker is a 0.28 m DICT_5X5_50 tag on a 0.35 m board, simulated as a visual model at 0.40 m height facing its station. Each goal is an approach pose about 0.67–0.97 m in front of its marker.

At every station the supervisor runs the same sequence:

1. **Readiness gate.** These conditions must hold before every goal:
   - `bt_navigator` is ACTIVE;
   - no monitored Nav2 action has an active goal;
   - each action status topic has exactly one known publisher;
   - fresh odometry shows the robot stationary.
2. **Navigate.** Send a `NavigateToPose` goal and wait a bounded time for acceptance, cancelling a late acceptance. After an abort the goal is retried once, and only after `follow_path` has been seen to stop. A second failure halts the mission.
3. **Settle.** After Nav2 reports success, the robot must stay below 5 mm/s and 0.01 rad/s on fresh odometry for 0.5 s, within 10 s.
4. **Verify.** The expected marker ID must appear in an image that meets all of these conditions:
   - captured after settling;
   - at most 1.0 s old and at most 0.2 s ahead of the node clock;
   - judged before the verification and station deadlines, while the robot is still stationary.

   A station that is not verified fails its task, and the mission continues.
5. **Complete.** After the last station, a final check waits up to 10 s for three conditions: the robot is settled, no Nav2 goal is active, and the status publishers are unchanged.

| Code | Meaning |
|---|---|
| `0` | All stations verified and the final check passed |
| `1` | Failed tasks, or completion not confirmed |
| `2` | Mission halted |
| `3` | Mission never started |
| `130` | Interrupted |

The full state machine is in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md#mission-state-machine).

</details>

A successful run ends with these log messages (ROS log prefixes omitted):

```text
FINAL CHECK: robot stationary and Nav2 idle.
========================================
WAREHOUSE MISSION COMPLETE: ALL TASKS SUCCEEDED
Total mission steps: 5
Successful tasks: 5
Failed tasks: 0
Unattempted tasks: 0
========================================
```

## Engineering contributions

**Developed for this project:**

- **Mission supervisor** (`warehouse_autonomy_node.py`, `nav2_supervision.py`): a non-blocking state machine with these parts:
  - a readiness gate over lifecycle state, action status and publisher identity;
  - goal tracking by goal ID;
  - bounded waits with retry and cancellation;
  - settling and final checks;
  - a pure marker-evidence predicate;
  - watchdogs on both simulation time and wall time;
  - signal-safe shutdown.
- **Station detector:** ArUco detection that publishes one detection message per processed image, carrying the source image's timestamp.
- **Station goals:** surveyed directly in the map frame, based on the frame analysis described below.
- **Map and simulation:**
  - the occupancy map, built with a scripted Cartographer coverage drive;
  - map-loading thresholds that keep never-observed cells unknown instead of free;
  - the warehouse world composition;
  - generated ArUco marker models;
  - a 100° pinhole camera model derived from TurtleBot3's `burger_cam`.
- **Nav2 configuration:**
  - tuned footprint, inflation, DWB and goal tolerances;
  - a behavior-tree variant whose costmap clears keep the static map;
  - a longer action-server acknowledgement timeout.
- **Verification tooling:**
  - tests that run the real mission node against a mock Nav2;
  - a reproducible trial runner and metrics extraction;
  - a CI workflow that runs a full Gazebo mission.

**Existing frameworks and algorithms used:** ROS 2 Humble, Nav2 (AMCL, NavFn, DWB, behavior trees, lifecycle management), Cartographer, Gazebo Classic, the ROBOTIS TurtleBot3 packages, the AWS RoboMaker warehouse models and OpenCV ArUco; see [Credits and license](#credits-and-license).

## Technical challenges and solutions

| Engineering challenge | Measured evidence |
|---|---|
| Coordinate-frame alignment | Earlier integrated build: maximum stop error per mission **0.099–0.127 m** (initial diagnostic stops: 0.18–0.50 m) |
| Mission correctness | Deterministic defect regressions pass on the corrected implementation |
| Nav2 action handling | Historical acknowledgement timeouts **19 → 0**; recovery behaviors **9 → 0** |
| Perception timestamps | Fault-injection tests reject pre-settling, delayed and invalid evidence |

<details>
<summary><strong>1. Coordinate-frame alignment and station-goal accuracy</strong></summary>

- **Problem.** The first implementation completed missions but stopped 0.18–0.50 m from the intended station poses.
- **Diagnosis.** The goals were measured in Gazebo's world frame but executed in the SLAM map frame, whose orientation is arbitrary. A relative rotation of about 2° between the two frames, plus an offset, accounted for most of the error.
- **Solution.** A new map with station goals surveyed directly in its frame: the robot is placed at each intended pose and its localization estimate recorded. This is how goals would be set on a real robot. Simulator ground truth is used only for evaluation.
- **Measured evidence.**
  - A ground-truth frame correction reduced mean station error from 0.35 m to 0.07 m, confirming the diagnosis. The final method replaced this correction with goals surveyed directly in the map frame.
  - In the later integrated missions, the largest true stop error per mission was 0.099–0.127 m.
  - The measured stop error can exceed the configured 0.12 m xy goal tolerance because the goal checker evaluates AMCL's pose estimate at the moment of success, whereas the reported error measures the robot's final stopped position against simulator ground truth.
  - Reports: [frame analysis](docs/validation/phase1_station_frames/REPORT.md), [re-mapping and survey](docs/validation/phase2b_slam_remap/REPORT.md).

</details>

<details>
<summary><strong>2. Mission correctness and completion criteria</strong></summary>

- **Problem.** The original mission counted a station as verified when Nav2 reported success and any marker ID then arrived.
- **Diagnosis.** This configuration uses Nav2's `SimpleGoalChecker` (stateful; xy tolerance 0.12 m, yaw tolerance 0.07 rad). It checks position and heading only; meeting both does not show that the robot has stopped, and recordings showed success reported while the robot was still moving. A later review of the completion logic found three defects:
  - the final check ignored a lost, replaced or duplicated Nav2 status publisher;
  - future-stamped images were accepted;
  - evidence judged at or after a deadline could still be committed.
- **Solution.**
  - An explicit settling check on fresh odometry after success, and a final settled-and-idle check.
  - Goal tracking by goal ID.
  - An evidence predicate with exact integer-nanosecond limits, which fails closed when a deadline is missing.
- **Measured evidence.** Deterministic regression tests reproduce each defect: they fail by assertion on the previous implementation and pass on the current one, and positive controls pass on both. [Release notes v1.1.1](docs/release/RELEASE_NOTES_v1.1.1.md).

</details>

<details>
<summary><strong>3. Nav2 action handling and lifecycle supervision</strong></summary>

- **Problem.** Early missions showed orphaned goals and unexplained recovery behaviors. The outer navigation goal sometimes failed while `follow_path` kept running.
- **Diagnosis.**
  - Under simulation load, the behavior tree's 20 ms action-server acknowledgement budget expired, each time leaving a sub-goal unacknowledged and triggering recovery.
  - The mission node blocked inside callbacks, so it could not observe what Nav2 was still doing.
- **Solution.**
  - Raise the acknowledgement timeout to 200 ms.
  - Rewrite the mission as a non-blocking state machine that gates every goal on lifecycle state, on the status of eight Nav2 action servers and on publisher identity.
  - Bound every wait, cancel late acceptances, and retry an abort only after the controller is seen to stop.
- **Measured evidence.**
  - In the diagnostic comparison, acknowledgement timeouts fell from 19 to 0 and recovery behaviors from 9 to 0 ([timing report](docs/validation/phase3_timing_sync/REPORT.md)).
  - Mock-Nav2 tests cover rejection, lost and late responses, aborts, retries, clock stalls and SIGINT/SIGTERM.

</details>

<details>
<summary><strong>4. Perception timestamps and fresh visual evidence</strong></summary>

- **Problem.** The detector published a bare marker ID with no timestamp. A marker seen during the approach, or a delayed message, could verify a station.
- **Diagnosis.** Without the image's acquisition time, the supervisor could not tell whether the robot was stationary when the evidence was captured.
- **Solution.**
  - The detector publishes one `vision_msgs/Detection2DArray` per processed image, carrying the image's header, and publishes nothing for frames it cannot convert.
  - The supervisor accepts an observation only if it was captured after settling, is fresh, is not ahead of the clock beyond a small tolerance, and is judged before its deadlines.
- **Measured evidence.** Fault-injection runs covered five cases: images captured before settling, delayed messages, wrong IDs, legacy unstamped messages and a moving robot. Only images captured after settling were accepted ([mission-verification report](docs/validation/phase6_mission_verification/REPORT.md)).

</details>

## Validation and results

### Current implementation: CI on pull request #18

[GitHub Actions run 47562785155](https://github.com/Sara-Esm/ros2-autonomous-warehouse-navigation/actions/runs/47562785155) tested pull request #18 at commit `2bb3019`. Its tracked files match the merged `main` commit `a2402ae`. Both jobs passed. Later presentation changes do not change the engineering implementation.

| Job | Result |
|---|---|
| `warehouse-tests`: mission, perception, marker, configuration and lint tests | 207 tests: 202 passed, 5 skipped, 0 failures, 0 errors |
| `gazebo-smoke`: full Gazebo mission on a virtual display with software rendering | 5/5 mission steps succeeded, 0 navigation failures, 0 retries, final stationary and Nav2-idle check passed, exit code 0. About 407 s wall-clock time from the first mission step to the final summary |

### Historical: integrated validation on an earlier build

These six full missions (three headless, three graphical) ran on a development machine with software rendering. They were recorded before the latest changes: the completion and evidence fixes, the detector's handling of unconvertible frames, and the RViz configuration. They describe the navigation behavior of an earlier build, not the exact current implementation.

| | Headless | Graphical |
|---|---|---|
| Missions completed, exit code 0 | 3/3 | 3/3 |
| Stations verified | 15/15 | 15/15 |
| Max station position error per mission (true stop vs intended pose) | 0.099–0.127 m | 0.099–0.117 m |
| Nav2 acknowledgement timeouts / recovery behaviors | 0 / 0 | 0 / 0 |

These runs show repeatable completion under the tested conditions. They do not establish a reliability rate. Details: [integrated validation report](docs/validation/phase7_integrated_validation/REPORT.md); all reports: [`docs/validation/README.md`](docs/validation/README.md).

## Installation and execution

Requirements: Ubuntu 22.04, ROS 2 Humble (desktop), Gazebo Classic 11. The package list and build command match the CI workflow ([`.github/workflows/warehouse-humble.yml`](.github/workflows/warehouse-humble.yml)).

```bash
sudo apt install python3-colcon-common-extensions python3-opencv python3-pytest \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3-gazebo ros-humble-rviz2 ros-humble-xacro \
  ros-humble-cv-bridge ros-humble-vision-msgs \
  ros-humble-ament-copyright ros-humble-ament-flake8 ros-humble-ament-pep257

git clone https://github.com/Sara-Esm/ros2-autonomous-warehouse-navigation.git ~/warehouse_ws
cd ~/warehouse_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select turtlebot3_description turtlebot3_navigation2 \
  warehouse_gazebo warehouse_perception warehouse_bringup
```

The project's `turtlebot3_navigation2` and `turtlebot3_description` packages override the apt versions. Building only these five packages skips ROBOTIS's real-robot driver in the vendored `src/turtlebot3`.

**Run the mission (two terminals):**

```bash
# Terminal 1: Gazebo, robot, Nav2, RViz and the ArUco detector (Nav2 is up after about 60 s)
cd ~/warehouse_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
export TURTLEBOT3_MODEL=burger_cam
ros2 launch warehouse_bringup warehouse_robot_system_camera.launch.py
#   headless: append  gui:=false use_rviz:=false debug_window:=false

# Terminal 2: the mission waits for Nav2 itself, then exits with its status code
cd ~/warehouse_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run warehouse_bringup warehouse_autonomy --ros-args -p use_sim_time:=true
echo "exit code: $?"
```

`TURTLEBOT3_MODEL=burger_cam` selects the project's Nav2 parameter file. Export it in Terminal 1 so that a different value already set in your shell cannot override that choice. Ctrl+C in Terminal 2 cancels any active goal and exits with code 130. To stop the mission or the simulation from a script, see [`docs/operation.md`](docs/operation.md#stopping-the-mission).

**Run the tests** (no Gazebo needed):

```bash
colcon test --packages-select warehouse_bringup warehouse_gazebo warehouse_perception --executor sequential
colcon test-result --verbose
```

**Run a recorded end-to-end trial.** This starts the simulation, runs the mission, stops everything and writes logs and a metrics summary to `audit_logs/`. The script sets `TURTLEBOT3_MODEL` itself, and it requires a clean tracked tree so that each trial maps to a commit. CI runs it with the same script under `xvfb-run`, with `LIBGL_ALWAYS_SOFTWARE=1` and `GAZEBO_MODEL_DATABASE_URI=""`.

```bash
scripts/run_mission_trial.sh 13
```

## Limitations and future work

### Limitations

- **Simulation only.** All results come from one world, one start pose and no hardware. They show repeatable completion under the tested conditions, not a reliability rate.
- **Marker presence, not marker pose.** Verification checks for the expected ID in a fresh image. There is no camera calibration or marker pose estimation, and the camera has no TF frame. The marker boards are visual-only models without collision geometry.
- **Occupancy-only navigation.** There are no lane or zone rules. The costmaps do not represent the painted floor markings.
- **No independent safety layer.** The settling and stop checks use the same odometry as the controller.
- **Constrained passages.** The tightest point of the route is a narrow passage on the Inventory Scan → Dispatch leg. Footprint clearance there was 0.25–0.32 m in the historical integrated missions, with two earlier observations at 0.21 m.
- **Controller behavior.** At the Loading Zone, where the robot turns about 180° to depart, DWB was observed to pause for 2–9 s before departing. The cause is unconfirmed.
- **Unknown space during execution.** The global planner avoids unknown cells, but the local costmap does not represent unknown space, so the executed path can cross cells that are unknown in the map.
- **Fixed configuration.** The waypoints are hard-coded, and Nav2 and the detector start on launch timers. The mission itself waits for actual readiness.

### Future work

- Calibrated marker pose estimation and a camera TF frame, so stations are verified by relative pose as well as by ID.
- Semantic navigation with explicitly defined operating-zone policies.
- Better controller behavior and more clearance in constrained passages.
- Deployment and validation on hardware.

## Supporting documentation

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md): nodes, topics, actions, TF, state machine, parameters
- [`docs/operation.md`](docs/operation.md): package layout, mission parameters, stopping the mission
- [`docs/validation/README.md`](docs/validation/README.md): validation reports and methodology
- [`docs/release/RELEASE_NOTES_v1.1.1.md`](docs/release/RELEASE_NOTES_v1.1.1.md): completion-logic fixes and their regression tests

## Credits and license

- [ROS 2 Humble](https://docs.ros.org/en/humble/) and [Nav2](https://docs.nav2.org/).
- [Cartographer](https://github.com/cartographer-project/cartographer_ros), used to build the map.
- [Gazebo Classic 11](https://classic.gazebosim.org/) with `gazebo_ros_pkgs`.
- [ROBOTIS TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3) (Apache 2.0), vendored in `src/turtlebot3`. The `burger_cam` Nav2 parameters in it were tuned for this project, and the project's camera model is derived from its `turtlebot3_burger_cam`.
- [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world) (MIT-0): warehouse building, shelving and clutter models.
- [OpenCV](https://opencv.org/) ArUco (`cv2.aruco`), `cv_bridge` and `vision_msgs`.

**Author:** Sara Esmaeili

**License:** MIT; see [LICENSE](LICENSE). Bundled third-party content (TurtleBot3, AWS RoboMaker models) keeps its own licenses.
