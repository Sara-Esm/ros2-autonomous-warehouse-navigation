# Phase 7: integrated validation (v1.1)

Branch `feat/integrated-validation`, from Phase 6 (`4cba097`). No code or parameter changes: this phase measures
the final system's repeatability in both operating modes, monitors the open observations, and prepares the
release. Each mode has **three** full missions. Six missions show repeatable completion under the tested
conditions; they do not establish a reliability rate.

## 1. Campaign

| Run | Mode | Instrumentation | Notes |
|---|---|---|---|
| H1 | headless | Phase 6 validation recording | no DWB recorder |
| H2, H3 | headless | same recording + DWB departure recorder | |
| G1, G2, G3 | graphical (preserved defaults: Gazebo client, RViz, detector window) | same as H2/H3 | |

- **Order and conditions:** run order H2, G1, H3, G2, G3, alternating modes. Each run started on a quiet host
  (load < 2) with an empty process group.
- **Configuration:** every run used the same Nav2 parameters (hash `cb66b92c…`), camera model, simulation launch
  and stations, as recorded in each run's `meta.txt`.
  - **H2, H3, G1, G2, G3 are hash-verified on the final implementation:** they ran on
    `feat/integrated-validation` at `4cba097` with no uncommitted source change, and their recorded mission-node
    (`77d5ecad…`) and detector (`f9514a38…`) hashes equal the v1.1 sources (`47789a7`).
  - **H1 is the successful Phase 6 validation mission**, reused here. It ran on `feat/mission-verification` at
    `fe93537` with an uncommitted source diff (sha256 `56bc4598…`), and its `meta.txt` records no mission-node or
    detector hash. The Phase 6 patch preserved in the backups has a different hash, so the available evidence
    cannot establish that H1's installed source was identical to v1.1.
  - *Correction note (2026-11-29, v1.1.1):* this item originally read "every run used the same installed
    configuration … the mission-node and detector hashes are recorded in each run's `meta.txt`", which is not true
    for H1.
- **Teardown:** by tracked process group, with the signal sent to `ros2 launch` only.
- **Nothing was excluded:** no run failed, and every run is reported.
- Evidence per run is in `data/<run>/`; the consolidated table is `data/integrated_table.md`.

## 2. Results per run

| | H1 | H2 | H3 | G1 | G2 | G3 |
|---|---|---|---|---|---|---|
| Mission / exit / verified | 5/5 / 0 / 5 | 5/5 / 0 / 5 | 5/5 / 0 / 5 | 5/5 / 0 / 5 | 5/5 / 0 / 5 | 5/5 / 0 / 5 |
| Final check (stationary, Nav2 idle) | passed | passed | passed | passed | passed | passed |
| Wall time / RTF | 418 s / 0.881 | 418 s / 0.880 | 469 s / 0.774 | 491 s / 0.748 | 560 s / 0.653 | 544 s / 0.676 |
| Position error max / mean | 0.099 / 0.075 m | 0.127 / 0.089 | 0.127 / 0.087 | 0.099 / 0.074 | 0.099 / 0.081 | 0.117 / 0.073 |
| Settled heading mean / max | 3.9° / 5.2° | 3.3° / 3.9° | 3.9° / 5.7° | 3.6° / 4.8° | 4.4° / 6.6° | 4.7° / 6.8° |
| Settling after goal success | 0.6–1.0 s | 0.6–1.1 | 0.6–1.1 | 0.7–0.9 | 0.5–1.1 | 0.6–0.9 |
| Marker evidence age at acceptance | 44–124 ms | 73–143 | 103–193 | 185–253 | 312–377 | 222–395 |
| Camera (sim) | 6.92 Hz | 7.19 | 4.70 | 4.15 | 2.63 | 2.69 |
| Controller / smoother, mission-window average (sim) | 10.5 / 21.3 Hz | 10.6 / 21.4 | 12.0 / 24.3 | 12.3 / 24.9 | 13.8 / 28.4 | 13.5 / 27.6 |
| Controller interval within legs, measured mean (sim) | 88.0 ms | 87.8 | 77.1 | 75.0 | 66.7 | 68.3 |
| Ack timeouts / late accepts after an ack timeout / behaviour overlap (definitions below) | 0 / 0 / 0 s | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| Controller aborts / recoveries (Spin/BackUp/Wait) | 1 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Loading→Inventory: time to turn 30° | **9.3 s** | **4.7** | 1.1 | **2.0** | 0.9 | **2.2** |
| Cruise reversals / nav-min | 0.93 | 1.31 | 2.09 | 1.89 | 2.08 | 2.46 |
| Total rotation | 1,935° | 2,066 | 2,025 | 2,105 | 1,984 | 1,906 |
| Angular accel p95 (LS ±0.1 s) | 1.58 rad/s² | 1.68 | 1.69 | 1.77 | 1.60 | 1.51 |
| South pinch: centre / footprint (window min) | 0.33 / 0.25 m | 0.37 / 0.29 | 0.32 / 0.25 | 0.40 / 0.32 | 0.33 / 0.25 | 0.32 / 0.25 |
| South pinch: plan clearance / robot off plan / AMCL error | 0.36 m / +0.6 cm / 4.5 cm | 0.43 / +1.7 / 10.4 | 0.32 / −1.3 / 4.0 | 0.43 / +1.0 / 6.8 | 0.36 / +1.2 / 10.9 | 0.32 / −0.6 / 12.9 |
| Stop offset toward marker (dx) | −0.097…+0.006 m | −0.127…+0.040 | −0.124…−0.020 | −0.095…+0.053 | −0.099…+0.018 | −0.111…+0.022 |
| Arrival to evidence judgment (settling + capture + age, from the mission log; sim) | 0.70–1.20 s | 0.70–1.30 | 0.80–1.30 | 1.09–1.20 | 0.90–1.70 | 0.90–1.50 |

**Measurement definitions** (`diagnostics_phase3/timing_metrics.py`, applied unchanged):

- *Late accepts after an acknowledgement timeout* (called "orphaned goals" earlier): a new goal of the same action
  first accepted after a behaviour-tree acknowledgement timeout. With 0 timeouts, this count is 0 by definition.
- *Behaviour overlap:* time during which two or more of spin, backup, wait and drive_on_heading are executing at
  once.
- Neither measures overlapping NavigateToPose goals. One navigation goal at a time is enforced by the mission
  design (numbered goals, readiness gate) and tested in the mock-Nav2 failure-path tests, not measured in these
  missions. *(Clarification added 2026-11-29, v1.1.1.)*

**Perception timing:** marker evidence age (above) is the image's acquisition age when the mission judged it, in
sim time. It is not the latency from goal success to station verified, which was a mean of 0.23 s wall in Phase 4
(before settling existed) and 1.10 s wall in Phase 6 (including the settling hold). In these missions, goal success
to evidence judgment (settling delay + capture offset + image age) was 0.70–1.70 s sim for H2–G3 and 0.70–1.20 s
for H1 (row above, computed from logged values with 0.01 s resolution).
| Live-unknown path / residual | 4.27 / 0.31 m | 3.47 / 0.15 | 3.62 / 0.40 | 2.37 / 0.00 | 3.17 / 0.30 | 3.53 / 0.46 |
| Shutdown (signal → group empty) | 10.5 s | 10.5 | 10.9 | 11.1 | 10.8 | 11.3 |

Signs: robot off plan "+" = toward the obstacle. Stop offset "+" = past the goal, toward the marker.

The two controller rows measure different things (§5, *Controller timing*). The mission-window average counts
messages over the whole mission, including the idle time between legs. The within-leg interval is measured from
`/local_plan` header stamps inside each navigation leg.

**Shutdown exit codes:**

- Every run: detector, `robot_state_publisher`, `spawn_entity` and (headless) gzserver finish cleanly. The
  Nav2 container is force-killed by `ros2 launch` (−9; upstream, Phase 6 §6).
- Graphical runs also have the `gazebo` wrapper exiting 255 in G1 and G2 (cleanly in G3) and `rviz2` exiting
  −11 in all three (upstream GUI teardown).
- No process survived any teardown. The process group was empty every time.
- **On the CI runner, shutdown differs** (run #10, §6): the Nav2 container exited with **−6** (SIGABRT, self-terminated
  during teardown) after the forwarded SIGINT and was not escalated. Everything was down in **4 s**, against
  10.5–11.3 s here. The runner installs Nav2 1.1.20 and this host 1.1.18, so upstream teardown differs by version and
  host. The "force-killed (−9)" statement applies to the development host.

**Host load** (`data/host_conditions.txt`):

- **Headless:** CPU 81–86% busy, load average 12–15.
- **Graphical:** CPU 92–96% busy, load average 27–32. Gazebo's client (about 180%) and RViz (about 105%) take
  CPU from gzserver, which lowers RTF and the camera rate.
- **H3 ran at a lower RTF, unexplained:** 0.774, against 0.880–0.881 for H1 and H2 in the same mode. Its Nav2
  container used about 100% of a core against about 70%, and the mission node 47% against 34%. No other host
  difference was found, so the **cause is unknown**. H3 completed normally (5/5, exit 0, position error max
  0.127 m).
- **Background load from the development session:** the Claude process (my session) ran throughout the
  campaign. It used about **8–14% of one CPU core** in every mission, headless and graphical. It is part of every
  run's host load, not a difference between runs.

## 3. Ranges by mode

| Measure | Headless (H1–H3) | Graphical (G1–G3) |
|---|---|---|
| Completion | 3/3, exit 0, 15/15 stations verified | 3/3, exit 0, 15/15 stations verified |
| Position error, max (per run) | 0.099–0.127 m | 0.099–0.117 m |
| Settled heading, mean / max (per run) | 3.3–3.9° / 3.9–5.7° | 3.6–4.7° / 4.8–6.8° |
| Settling after goal success | 0.6–1.1 s sim | 0.5–1.1 s sim |
| Marker evidence age at acceptance | 44–193 ms | 185–395 ms (limit 1.0 s) |
| Camera / RTF | 4.7–7.2 Hz sim / 0.77–0.88 | 2.6–4.2 Hz sim / 0.65–0.75 |
| Wall time | 418–469 s | 491–560 s |
| Footprint clearance at the south pinch | 0.25–0.29 m | 0.25–0.32 m |
| Ack timeouts, late accepts after a timeout, behaviour overlap, recoveries (§2 definitions) | 0 | 0 |
| Shutdown | 10.5–10.9 s | 10.8–11.3 s |

## 4. Comparison with the v1.0.1 baseline

The v1.0.1 figures come from the diagnostic mission (`docs/diagnostics/REPORT.md`, 2026-11-25). That was a single
graphical run with the 182° camera, world-frame goals and Nav2's 20 ms acknowledgement budget.

| Measure | v1.0.1 (diagnostic run) | v1.1 headless (3 runs) | v1.1 graphical (3 runs) |
|---|---|---|---|
| Mission completion | final step not observed (simulator crash) | 3/3, exit 0 | 3/3, exit 0 |
| Station position error (true stop vs intended pose) | 0.18–0.50 m (mean 0.35 m, max 0.504 m) | max 0.099–0.127 m | max 0.099–0.117 m |
| Nav2-internal failures from acknowledgement timeouts | 19 (13 planner, 6 controller) | 0 | 0 |
| Recovery behaviours | Spin, Wait, BackUp | 0 | 0 |
| Camera frames | 0.60 Hz sim, about 1.6 s latency | 4.7–7.2 Hz sim | 2.6–4.2 Hz sim |
| Marker evidence | unstamped ID, any time after arrival | image captured after settling, ≤ 0.2 s old | image captured after settling, ≤ 0.4 s old |
| Stationary check before verification and success | none | settled 0.5 s after success; final check | same |
| RTF | about 0.66 | 0.77–0.88 | 0.65–0.75 |
| Shutdown | not measured (crash) | project processes clean; container force-killed by launch; 10.5–10.9 s | same; GUI wrapper and RViz upstream exits; 10.8–11.3 s |

Intermediate phases are documented in their own reports (index: `docs/validation/README.md`).

## 5. Observations monitored

**Departure delay (Loading → Inventory).** This is the only leg start that needs a turn of about 180° with the
station wall behind the robot.

| Runs | Configuration | Time to turn 30° |
|---|---|---|
| Baselines B1–B3 | forward-point 0.1 m, yaw tolerance 0.15 | 0.8–0.9 s |
| Phase 5 validation | 0.325 m, 0.07 | 0.8 s |
| Phase 6–7 runs H1, H2, H3, G1, G2, G3 | 0.325 m, 0.07 | 9.3, 4.7, 1.1, 2.0, 0.9, 2.2 s |

- **H1's** 9.3 s ended in a Nav2 progress-checker abort, with an internal FollowPath restart, no recovery
  behaviour and no mission impact. The others resolved by themselves.
- **DWB decision evidence** (`data/stall_candidates.txt`), recorded only during this leg in H2–G3. In the
  stalled cycles of H2 and G3:
  - all 819 candidate trajectories were valid (419 in two cycles);
  - the chosen command was nearly still (vx 0, |vθ| 0.026 rad/s), with cost 46.40 (H2) and 46.20 (G3);
  - the best right and left turns cost 46.60 and 47.20 (H2), and 46.60 and 46.40 (G3);
  - the critic terms were dominated by `GoalAlign` (about 22) and `GoalDist` (about 19).
- **So this is a near-flat cost landscape:** turning in place barely changes the alignment and goal costs at a
  ~180° departure. The robot left when a full turn tied with or beat standing still, as new plans arrived.
- **Association:** delays of 2 s or more appear in 4 of 7 runs with the Phase 5 configuration and in 0 of 3
  baselines. That is an association with the configuration (plausibly the longer alignment point), **not an
  established cause**; the Phase 5 validation itself departed normally.
- **No parameter was changed.** A standard mitigation would be Nav2's `RotationShimController`, which rotates
  toward the path heading before handing over to DWB. It is future work and needs its own validation.

**Recorder overhead** (`data/departure_and_overhead.txt`):

- The recorder subscribed to `/evaluation` only during the 25 s wall window. DWB in Nav2 1.1.18 builds the
  evaluation every cycle by default (`publish_evaluation` and `publish_trajectories` default to true) but
  publishes only while subscribed.
- The controller held 9.5–10.0 Hz wall inside every window, the same as without the recorder.
- Window RTF was at most about 7% below the run average (H2, G3); in other runs it was not lower.
- The recorder caught only 0.5–1.4 evaluations per second: depth-1 publisher, large messages, Python
  deserialization. Departure timing is therefore taken from odometry.
- **Not a significant change:** these runs stay in the repeatability set.

**Angular-acceleration peaks.** The maxima (LS ±0.1 s) were 12.5–18.1 rad/s², and remain method-dependent
(Phase 6 §7). No peak claim is made. The p95 (1.51–1.77 rad/s²) stays below the baselines' 2.16–2.38 rad/s².

**Footprint clearance at the south pinch** (distinct observations, each counted once; H1 is the Phase 6
validation mission):

| Observation | Configuration | Footprint clearance (window minimum) |
|---|---|---|
| Baselines B1, B2, B3 (full missions) | forward-point 0.1 m, yaw tolerance 0.15 | 0.26, 0.27, 0.25 m |
| Phase 5 validation (full mission) | 0.325 m, 0.07 | **0.21 m** |
| Phase 5 matched south-route session | 0.325 m, 0.07 | **0.21 m** |
| Final integrated missions H1, H2, H3, G1, G2, G3 | 0.325 m, 0.07 | 0.25, 0.29, 0.25, 0.32, 0.25, 0.25 m |

- **All six final integrated missions** achieved **0.25–0.32 m**. Two earlier observations with the same
  configuration reached 0.21 m.
- **The lower tail extends below the baseline range** (0.25–0.27 m). The sample size does not establish a
  consistent clearance reduction, nor a population-level increase in variance.
- **The controller's share** is measurable separately: obstacle-directed tracking deviation rises monotonically
  with forward-point distance (Phase 5 report §3.2, §5).
- **Plan placement** varies as much: global-plan clearance at the pinch was 0.32–0.43 m, and the robot tracked
  the plan within ±1.7 cm in every Phase 7 run.
- The original clearance criterion is not shown to be met.

**Collisions:** none observed in any mission.

- The minimum robot-centre clearance to the true geometry was 0.32 m (all legs, all runs), always at the south
  pinch.
- The **modelled collision outline** (base box and wheels from the robot's SDF, **excluding the LiDAR housing
  overhang**) extends at most 0.135 m from the centre (rear corners at −0.102 m, ±0.089 m). For that outline,
  clearance is at least 0.32 − 0.135 = 0.185 m everywhere, and the measured value at the pinch was 0.25 m or
  more.
- These figures are computed from recorded truth poses and a 5 cm raster of the geometry (±0.025 m
  quantization). The quantization is a measurement uncertainty, **not a comprehensive safety bound**, and
  nothing here is a safety certification.

**Station displacement against the camera detection envelope:**

- **Observed stops:** along-heading offsets (dx) ranged from **−0.127 to +0.053 m** over the six missions. In 5 of 6
  runs, at least one stop was past the goal (largest +0.053 m, G1).
- **Envelope (Phase 4 §5.1):** detection held at every tested pose from 0.25 m short of the goal up to the goal,
  across ±0.25 m lateral offset and ±11.5° heading. At +0.125 m, 12 of 60 poses failed, all at combined lateral and
  heading offsets.
- **So:** stops short of the goal lay inside the tested reliable region. Stops past it (up to +0.053 m) lay in a
  band the grid did not sample: its nearest points are the goal, where every pose was detected, and +0.125 m. Every
  station was verified with fresh evidence.
- **Limits:**
  - The envelope is a grid in each station's approach frame. It says nothing about other approach directions or
    headings beyond ±11.5°.
  - Stops beyond the goal show that the "all stops short" assumption no longer holds (Phase 4b §6, Phase 5 §3.2).
    Verification does not rely on it.

**Controller timing** (`data/controller_intervals.txt`, `scripts/leg_intervals.py`; computed from the existing
bags, no new simulation). Three quantities are kept apart:

1. **Configured:** `controller_frequency` 10.0 Hz, paced on **wall** time (Phase 4b §5). The expected sim-time
   interval is therefore 100 ms × RTF. This is a calculation.
2. **Mission-window average** (the "Controller / smoother" row in §2): messages divided by the whole mission
   window. The controller does not publish while the robot settles, verifies and waits between legs, so this
   average **understates** the in-navigation rate. It is not the controller's rate.
3. **Measured within legs:** the differences between consecutive `/local_plan` header stamps from goal acceptance
   to goal success, in all five legs.

| Missions (final controller) | In-leg RTF | Calculated 100 ms × RTF | Measured mean interval | Intervals > 150 ms |
|---|---|---|---|---|
| Phase 5 validation | 0.870 | 87.0 ms | 87.4 ms | 0 of 3,584 |
| H1 (Phase 6 validation) | 0.876 | 87.6 | 88.0 | 1 of 3,643 (max 272 ms) |
| H2 / H3 | 0.876 / 0.767 | 87.6 / 76.7 | 87.8 / 77.1 | 4 of 3,654 / 0 of 4,084 |
| G1 / G2 / G3 | 0.746 / 0.659 / 0.674 | 74.6 / 65.9 / 67.4 | 75.0 / 66.7 / 68.3 | 1 / 12 / 3 (max 238 ms) |

- **Measured and calculated agree within 1 ms in every mission.** The Phase 4, 4b and Phase 5 baseline bags agree as
  well. Inside legs, the controller ran at its configured 10 Hz wall rate.
- **Stamp quantisation:** the header stamps are quantised at 34 ms of sim time, so individual intervals take the
  values 34, 68, 102 ms and so on. The per-mission mean is the measurement; p5–p95 lay within 34–102 ms.
- **Observed range:** with the final controller, missions completed 5/5 at measured mean within-leg intervals of
  **66.7–88.0 ms sim** (in-leg RTF 0.66–0.88). Longer gaps were rare (at most 12 per mission over 150 ms, max 272 ms).
- **Not a robustness guarantee:** behaviour outside this range is not characterised. That includes RTF below 0.66
  (which also lowers the camera rate) or above 0.88, and other hosts.
- **Phase 5 link:** the controller was tuned at in-leg RTF 0.86–0.87 (intervals 86–87 ms), and Phase 7 then
  exercised it down to 67 ms.
- **CI:** CI runs record no bag. The interval on the runner (RTF 0.835 in run #10) is calculated as about 84 ms, not
  measured.
- **Correction to Phase 4b:** its "93 ms" and "RTF ≥ about 0.94" figures came from the mission-window average (see
  the note in Phase 4b §5).

**Unknown space:**

- The live-unknown path was 2.37–4.27 m per mission, measured against global-costmap snapshots 1.8 s apart.
- The residual still unknown in the next snapshot was 0.00–0.46 m.
- The same snapshot-lag and alignment limitations apply (Phase 4 §8, Phase 4b §6).

## 6. Tests and CI

**Automated tests: local, verified CI and predicted totals are labelled separately.**

| Where | Source | Collected | Passed | Failed | Skipped |
|---|---|---|---|---|---|
| Development host (full Humble install) | local `colcon test`, final code | 108 | 105 | 0 | 3 (`test_copyright` ×3) |
| CI `warehouse-tests`, **verified** | run #10 (id 46186345175) job log, line 42, read by the repository owner | 108 | 103 | 0 | 5 |
| CI, integration PRs #7–#15 | job passed; totals not read (job logs need admin rights) | – | – | 0 | – |
| CI, Phase 2b (PR #10), **predicted** before the result | collect-only at `c638b55` | 74 | 71 | 0 | 3 |

The predicted row is a prediction: the Phase 2b job passed, but its totals were not read.

- **Skips in CI, deduced** (the log shows totals only):
  - 3 are the copyright tests;
  - `test_model_differs_from_installed_only_in_camera_sensor` skips because `turtlebot3_gazebo` is not installed in
    the job;
  - that leaves exactly one skip. The map-server integration test is two cases that skip together, so it is not among
    the skips: **both cases of `test_loaded_occupancy_grid_matches_pgm_classes_cell_by_cell` executed and passed**;
  - the remaining skip is `test_bt_differs_from_stock_only_in_global_clears` (`nav2_bt_navigator` is not installed).
- **Coverage limitation:**
  - `test_navigation_matches_vendored_launch_structure` runs in CI, because the vendored launch is in the repository.
  - The two **installed-package equivalence guards** (stock BT, installed camera model) need extra apt packages, so
    they run only on a full development install. CI would not catch upstream drift in either.
  - They stay comparisons against the installed packages, deliberately not static snapshots: detecting upstream
    drift is their purpose. The fix is a maintenance item (release notes, *After v1.1*).
- **Workflow:** `.github/workflows/warehouse-humble.yml` runs `warehouse-tests` and `gazebo-smoke` on pull requests
  into `main`, plus manual dispatch. Phase 2a added `ros-humble-nav2-map-server`; Phase 6 added
  `ros-humble-vision-msgs`.
- **Timing headroom:** the local suite takes about 6.6 min. On GitHub the test job took about 4–7 min against a 30 min
  limit, and the Gazebo job about 10 min against 50 min.
- **Branch protection:** `main` is protected by a repository ruleset that requires `warehouse-tests` and
  `gazebo-smoke` (up-to-date branches not required), requires a pull request, and blocks deletion and force-push.
  (Corrected: the first version of this report checked only the classic protection API, which shows none of this.)

**CI mission evidence and provenance.** Each run lists the commit the runner actually checked out. Pull-request runs
test GitHub's temporary merge commit of the PR into `main`, not the branch head. Artifacts are kept locally
(`ci_artifacts/`, not committed); their sha256 is listed.

| Run | Event / tested commit | Nav2 params sha256 | Result | RTF / cores | Artifact sha256 |
|---|---|---|---|---|---|
| #10, id 46186345175 | `workflow_dispatch` on this branch, `8cd7e3f` itself | `cb66b92c…` (identical to every local Phase 6–7 run) | 5/5, exit 0, final check passed; 0 failures, retries, recoveries | 0.835 / 4 | `98a17bb4…` |
| #14, id 46199776676 (Phase 2b, PR #10) | `pull_request`, merge ref `b60bbcb` (parents `9e62745`, `c638b55`; tree identical to `c638b55`) | `b68495fa…` (identical to Phase 2b's local run) | 5/5, exit 0; 0 failures, retries, recoveries | 0.860 / 4 | `74787927…` |

- **Run #10 on the final code** (graphical, Xvfb): settling took 0.6–1.2 s, and the marker evidence was 132–175 ms
  old, captured 0.03–0.17 s after settling. `warehouse-tests` passed in the same run. Its source tree (`src/`,
  `scripts/`, `.github/`) is identical to the merged Phase 6 (`eecd61d`).
- **Signal-reset wrapper across hosts:** on the runner, `scripts/run_mission_trial.sh` started `ros2 launch` through
  `scripts/sigdfl_exec.py`. Launch logged "user interrupted with ctrl-c (SIGINT)" and forwarded it to every process,
  so the wrapper restored SIGINT handling on a second host.
- **Shutdown across hosts:**
  - Runner: the system was down in **4 s**. The Nav2 container exited with **−6** (SIGABRT, self-terminated during
    teardown) and was not escalated, with no "failed to terminate" lines. The detector, gazebo and
    `robot_state_publisher` exited cleanly; `rviz2` exited −11 (upstream).
  - Development host: down in 10.5–11.3 s. Launch killed the container (−9) after it ignored SIGINT and SIGTERM.
  - The runner installs Nav2 1.1.20 and this host 1.1.18 (recorded in Phase 2a), so upstream teardown differs by
    version and host.
- **Acknowledgement timeouts across hosts (Phase 2b, run #14):**
  - The pre-Phase 3 configuration (20 ms budget, full global clears) logged **1** acknowledgement timeout
    (`compute_path_to_pose`) on the 4-core runner at RTF 0.86. It triggered 1 full global-costmap clear, with no
    planning failure, recovery or retry afterwards.
  - This is consistent with the Phase 3 finding that these timeouts are not caused by low RTF alone. It is a single
    observation, not a rate.
  - A prediction was recorded before the result was inspected, and it matched: most likely a pass, a non-zero
    timeout count, and no map, goal or marker failures.
  - Orphaned goals cannot be measured from the CI artifact.

**Integration.** Every phase was merged into `main` with a merge commit, in the order of
`docs/release/INTEGRATION_PLAN.md`, after both required checks passed on the PR head. Each time, the resulting `main`
tree was identical to the merged head:

| PR | Phase | Head | CI run id | Merge commit |
|---|---|---|---|---|
| #7 | v1.0.1 diagnostic investigation | `6dad6f5` | 45725175497 | `2e42ba4` |
| #8 | 1 | `69befa2` | 46192048725 | `064cd13` |
| #9 | 2a | `8b048f6` | 46195575398 | `9e62745` |
| #10 | 2b | `c638b55` | 46199776676 | `34bc695` |
| #11 | 3 | `3817e8b` | 46203509507 | `b6d767a` |
| #12 | 4 | `1b1f48d` | 46204993722 | `810f5cb` |
| #13 | 4b | `6730dc7` | 46225644948 | `aa09ace` |
| #14 | 5 | `fe93537` | 46227217419 | `6f7c1a7` |
| #15 | 6 | `4cba097` | 46228856882 | `eecd61d` |

Phase 7 (this branch) is documentation and evidence only: compared with `eecd61d`, no file under `src/`, `scripts/`
or `.github/` differs.

## 7. Acceptance

| Criterion | Result |
|---|---|
| Repeatable completion in both modes | **Met:** 3/3 headless and 3/3 graphical, exit 0. Five missions are hash-verified on the final implementation; H1 is the separate Phase 6 validation mission (§1) |
| Station verification with fresh perception evidence | **Met:** 30/30 visits; evidence captured after settling, 44–395 ms old |
| Explicit stationary-state completion | **Met:** every station settled; final check passed in 6/6 |
| No overlapping or orphaned navigation goals in tested scenarios | **Met as measured:** 0 acknowledgement timeouts (so 0 late accepts by definition) and 0 s behaviour overlap in all runs (§2 definitions); one navigation goal at a time is enforced by design and tested in the failure-path tests, not measured in the missions |
| No collisions in the tested missions | **Met:** for the modelled collision outline (excluding the LiDAR overhang), clearance ≥ 0.185 m by geometric bound and ≥ 0.25 m measured at the pinch; not a safety bound |
| Positioning within 0.15 m | **Met:** max 0.127 m |
| Transparent reporting of clearance, timing and shutdown limitations | **Met:** §5 and the Phase 5–6 reports |
| Passing automated tests | **Met:** locally 105 passed, 0 failed, 3 skipped (copyright); in CI 103 passed, 0 failed, 5 skipped (copyright and the two installed-package guards, §6) |

**Limitations carried into v1.1:**

- The departure delay (§5).
- The south-pinch clearance variation.
- Method-dependent acceleration peaks.
- Nav2's container being force-killed at shutdown on the development host (on the CI runner it self-aborts), and
  upstream GUI teardown exits.
- Simulation only: six missions on one machine (five hash-verified on the final implementation, plus the Phase 6
  validation mission H1), plus CI missions on GitHub runners.
- The CI test job does not run the two installed-package equivalence guards (§6).
- Controller timing is characterised only for measured within-leg intervals of 66.7–88.0 ms sim (§5).
