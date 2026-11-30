# v1.1.1 release notes (prepared, not yet tagged)

v1.1.1 is a bounded correctness patch to v1.1 (`47789a7`). It fixes three defects in the mission node's
evidence and final-check logic, found by an independent read-only audit, and corrects five documentation
findings. It changes no Nav2 parameter, map, station, camera model, launch file, detector logic or CI workflow.
All results are from simulation; nothing here is a hardware safety function.

## Fixes

### F1: the final check ignored lost, replaced or duplicated Nav2 status publishers

`final_check_unmet()` confirmed completion from the last status each Nav2 action server had reported. If a
server's status publisher had disappeared or been replaced while its last report was idle, the mission still
confirmed completion. The readiness gate and the halt observation already checked publisher identity; the final
check did not.

- **Now:** the final check also calls `publisher_problems()`. Completion is confirmed only if every monitored
  action status topic has exactly one publisher, identical to the one recorded when the last goal was sent.
  Otherwise the check stays unmet; after `final_check_timeout` (default 10 s, simulation time, unchanged) the
  mission reports `FINAL CHECK FAILED` and exits 1.
- **Goals are tracked by goal id** (`ActionActivityTracker`, review revision 4). Previously the latest status array
  on a topic replaced everything known about that action, so a temporary duplicate publisher could send an empty
  array, erase an executing goal reported by the original server, and disappear again before the final check
  compared publisher identities. Now a goal reported active stays active until a status array reports the same
  goal id as succeeded, canceled or aborted. An empty array, or one that omits the goal, does not clear it, and a
  late active report for a goal already seen terminal is ignored. The final check (and the readiness gate and
  halt observation, which use the same tracker) therefore waits for the goal's matching terminal status.
- **Why the goal id, not the publisher:** Humble's rclpy does not tell a subscription which publisher sent a
  message (its message info has only source and receive timestamps), so the status cannot be attributed to the
  original publisher directly. The goal id is the available match. A publisher that reported the original
  goal's id as terminal would still clear it.
- **Evidence that terminal statuses arrive:** in the six Phase 6–7 recordings with Nav2 status topics, all 4,902
  goals reached a terminal status, and each terminal status was repeated in a median of 350–460 later arrays; the
  only goals listed once are in each recording's final array. Most terminal statuses were repeated. In the H2
  recording, omitting the final NavigateToPose status array left one goal unresolved, and the tracker correctly
  withheld completion. A goal whose server dies before reporting a terminal status stays active, so the gate or final check
  fails closed.
- **Limits:** publisher identity shows only that the reporting server was not lost, replaced or duplicated. It
  does not prove that the last status is fresh.

### F2: future-dated image stamps were accepted

The image-age bound was one-sided, so an observation stamped in the future (for example 1 hour ahead) was
accepted, and the success log reported a negative age.

- **Now:** an observation is rejected if its acquisition stamp is more than `marker_future_tolerance` ahead of
  the node clock. New parameter `marker_future_tolerance`, default **0.2 s** (simulation time); it must be finite
  and nonnegative, or the node refuses to start. It is declared as a double, and rclpy refuses overrides of any
  other type (string, bool, integer such as `0`, array) with `InvalidParameterTypeException`, so the finite and
  nonnegative check is the only validation needed. Use `0.0`, not `0`. It is read once at startup and logged with
  the other verification parameters.
- **Exact limits (review revision 4):** both limits are converted once at startup to whole nanoseconds with
  `seconds_to_limit_ns()`: `floor(seconds × 10⁹)`, computed exactly from the double, so a limit is never rounded
  upward (for an integer age, `age ≤ limit` holds exactly when `age ≤ floor(limit × 10⁹)`). Large finite values
  such as `marker_future_tolerance = 1e300` are handled without overflow, and `marker_max_age = +inf` still means
  no age limit, as in v1.1. `marker_max_age = NaN` or `-inf` is now refused at startup; in v1.1 NaN silently
  disabled the age check and `-inf` rejected every observation.
- **Why a tolerance:** Gazebo publishes `/clock` at 10 Hz simulation time (the launch file does not change the
  `gazebo_ros_init` default; the Phase 7 H2 bag shows 8.8 Hz wall at RTF 0.88), so the node's clock can trail a
  fresh image stamp by up to about one clock period. 0.2 s allows two. It accommodates the observed clock
  granularity; **it is not a guaranteed clock-synchronization bound.**

### F3: evidence judged at or after a deadline could be committed

The marker callback latched a confirmation without checking any deadline, and the state machine acted on the
latch before it checked for expiry. Evidence captured and judged after the verification or station deadline was
therefore committed as success by the next tick.

**Contract now** (`marker_evidence_rejection()`, a pure function with keyword-only integer-nanosecond arguments;
`D` is the earlier of the verification deadline and the station deadline):

| Condition | Accepted when |
|---|---|
| Acquisition inside the verification window | `window_start ≤ stamp < D` |
| Judgment (callback time on the node clock) before the deadline | `judged < D` |
| Image age | `judged − stamp ≤ marker_max_age` (1.0 s) |
| Future stamp | `stamp − judged ≤ marker_future_tolerance` (0.2 s) |
| Content and motion at judgment | expected ID present; robot stationary |

- **Delayed state-machine processing:** a confirmation judged before `D` is latched with its judgment time. If
  the next tick runs after the verification deadline but before the station deadline, it is committed (the
  evidence was judged in time; the tick period is 0.1 s wall). The state machine never commits success at or
  after the station deadline: it then fails the station (`VISION VERIFICATION FAILED: …: station deadline
  expired`).
- **Missing deadline information fails closed:** both deadlines are always set while verifying. If either is
  missing, the observation is rejected (`verification deadline unavailable`) instead of being judged against one
  deadline only. Both are cleared when a station ends. In the patched control flow this reason is never recorded:
  the station deadline is set when settling starts and the verification deadline in the same call that enters
  VERIFYING, and the marker callback runs only while VERIFYING, serialized with the state machine. It is a
  fail-closed guard, reached in the tests only by clearing a deadline directly.
- **Received before the deadline, processed after:** Humble's rclpy does not give a subscription callback the
  time the message was received, so the earliest time the node knows of the evidence is the callback time. An
  observation already queued before `D` whose callback runs at or after `D` is rejected. This is conservative;
  the difference is bounded by executor latency.

## Tests

| Where | Collected | Passed | Failed | Skipped |
|---|---|---|---|---|
| Development host (full Humble install), v1.1.1 | 206 | 203 | 0 | 3 (copyright, by design) |
| CI `warehouse-tests` | not yet run (expected 201 passed, 5 skipped: copyright and the two installed-package guards) | | | |

New tests: 98. By file: 56 in the new `test_marker_evidence_predicate.py`, 33 in the new
`test_completion_contract.py`, 7 added to the existing `test_nav2_supervision.py` (whose existing tracker test
now gives each goal its own id, as real action servers do), and 2 added to the existing
`test_mission_verification.py`.

By role:

| Group | File | Count | On v1.1 | On v1.1.1 |
|---|---|---|---|---|
| Deterministic defect scenarios | `test_completion_contract.py` | 15 | all fail, by assertion | pass |
| Deterministic defect scenarios (goal tracking) | `test_nav2_supervision.py` | 3 | all fail, by assertion | pass |
| Positive controls | `test_completion_contract.py` | 18 | pass | pass |
| Positive controls (goal tracking) | `test_nav2_supervision.py` | 4 | pass | pass |
| Patch-only: predicate, parameter, limit and fail-closed tests | `test_marker_evidence_predicate.py` | 56 | not applicable (new interfaces) | pass |
| ROS integration regressions | `test_mission_verification.py` | 2 | both fail, by assertion | pass |

Against review candidate `6df56592` (revision 3), the 4 goal-tracking defect scenarios and 2 of the limit controls
(`marker_max_age = +inf`, and a 1 ns violation of a fractional limit) fail; the rest of those files pass.

- **Defect scenarios:** F1 with a missing, replaced or duplicated publisher and the timeout path (4), and a
  temporary duplicate's empty array erasing an executing goal (1 node-level, 3 tracker-level: empty array, array
  omitting the goal, late active report after terminal); F2 stamps
  1 ns and 10 s beyond the tolerance, and 1 h ahead, which the acquisition deadline rejects first (3); F3
  judgment at and 1 ns after each deadline in both orderings, acquisition at the deadline, no commit at the
  station deadline, and judgment after the deadline followed by a tick (7). Rejections are checked by their
  recorded reason, not only by the absence of a confirmation.
- **Positive controls:** unchanged publishers, an active goal still blocking, the stamp exactly at the
  tolerance, the age and window boundaries (with their reasons), the default deadline ordering, judgment 1 ns
  before each deadline, acquisition 1 ns before the deadline, a late tick that still commits, a commit 1 ns before
  the station deadline, the documented defaults, including `final_check_timeout` 10 s on the node clock;
  `marker_max_age = +inf` as no limit and a fractional `marker_max_age` enforced without rounding (3); and, for
  goal tracking, each terminal state clearing its own goal (3) and goals tracked per action (1).
- **Patch-only tests** use interfaces that do not exist in v1.1, so they are not counted as defect
  reproductions: predicate boundaries and reasons (including future stamps against the real deadline),
  keyword-only arguments, parameter type, value and default, missing deadlines, deadline clearing, and exact
  limit conversion (`+inf`, `1e300`, fractional nanoseconds, refused NaN and `-inf`).
- **Integration:** the full mission against the mock Nav2, with the `spin` status publisher lost or replaced
  after the last goal was sent. The test waits until the mission observes the change in the ROS graph and
  checks that this happened before the final check began. The duplicate-publisher case is covered
  deterministically only: the mock republishes its status every 50 ms, unlike a real server, which publishes on
  change, so the mock would restore an erased goal by itself.
- **Mock Nav2:** now gives each activity episode its own goal id and keeps finished goals listed as SUCCEEDED, as
  a real action server does; with goal-id tracking, an empty array no longer ends an activity.

**Pre-existing test-harness exception (unchanged):** the mock-Nav2 mission tests can print "The following
exception was never retrieved: cannot use Destroyable because destruction was requested".

- **Source** (traceback captured with a temporary pytest plugin): `rclpy/task.py:254` → `executors.py:437` or
  `:444` (`gc.trigger()`) → `guard_condition.py:33`, `InvalidHandle`. It is the test harness's
  `MultiThreadedExecutor` triggering its guard condition after `MissionHarness.close()` shut it down.
- **v1.1 code with v1.1 tests**, 11 mission-verification tests, output capture off, 2 runs: 16 and 7
  occurrences; 11/11 passed both times. With capture on (57 mission tests, 2 runs), none is visible and all
  pass.
- **v1.1.1:** the final-check selection (4 tests) printed 5, 3, 0, 0 occurrences in 4 runs with capture on
  and 10 in 1 run with capture off; all 4 tests passed every time. Full suites (2 runs through `colcon test`,
  pytest's default output capture on, JUnit XML without captured output): none visible in the logs. Output
  captured during passing tests is discarded, so this is not an independent count of occurrences.
- **Not a mission failure:** no test fails because of it, and none of the 249 recorded launch and mission logs
  contains it. The mission executable uses `rclpy.spin_once` on a single node, not the harness's executor. Left
  unchanged: it is outside this patch.

## Historical evidence replay

Seven recordings contain stamped evidence, with 5 accepted observations each. Inputs come from the mission
logs: image age (1 ms resolution), capture time after settling and settling delay after goal success (0.01 s).
Parameters were not recorded in any run (each mission was started with only `use_sim_time`).

| Group | Recordings | Observations | Conditions evaluated | Result | Smallest margins |
|---|---|---|---|---|---|
| A: parameters verified | H2, H3, G1, G2, G3 (node hash = v1.1), CI run #10 (node source = v1.1) | 30 | all, with the v1.1 defaults | 30/30 accepted | future 273 ms, age 605 ms, deadline 14.30 s |
| B: H1, Phase 6 validation | H1 (node source and parameters not recorded) | 5 | window start, future tolerance, IDs only | 5/5 accepted | future 244 ms; age and deadline not evaluated |

- **Unavailable in every recording:** the exact node-clock judgment time (derived from the rounded logged age),
  the stationarity verdict at judgment (taken from the original acceptance), the station-commit time on the node
  clock, the status-publisher identities at the final check (so F1 cannot be assessed), and every rejected
  observation (only per-reason counts are logged).
- **What the replay does not show:** every replayed age is positive (44–395 ms), so no future-dated stamp was
  exercised. The replay shows that the new checks would not have rejected the recorded evidence; it does not
  validate the choice of 0.2 s, which rests on the 10 Hz `/clock` granularity.
- **Not included:** earlier recordings (Phases 1–5, CI run #14) predate stamped evidence.

## Documentation corrections

- **D1, perception timing:** the v1.1 notes said "verification follows arrival within 0.1–0.4 s", which was the
  Phase 4 measurement before settling existed. The notes now separate four quantities: image acquisition age at
  judgment (Phase 7, 44–395 ms sim); goal success to station verified in Phase 4, before settling (mean 0.23 s
  wall); the same in Phase 6, including settling (mean 1.10 s wall); and goal success to evidence judgment in the
  Phase 7 final missions H2–G3 (0.70–1.70 s sim, from the mission logs).
- **D2, H1 provenance:** five missions (H2, H3, G1, G2, G3) are hash-verified on the final implementation; H1 is
  the separate successful Phase 6 validation mission, whose installed source cannot be shown identical to v1.1.
- **D3, overlap and orphaned goals:** these counts measure goals accepted late after an acknowledgement timeout
  (0 by definition when there are none) and time with two or more behaviour servers executing at once. They do not
  measure overlapping navigation goals.
- **D4, camera TF:** `camera_link` is not in the TF tree (the URDF has no camera); `ARCHITECTURE.md` listed it.
  Not implemented here.
- **D5, operational reference:** `docs/operation.md` listed the legacy marker topic as the mission's input, omitted
  the Phase 6 parameters, gave the yaw goal tolerance as 0.15 rad (0.07 rad since Phase 5) and described shutdown
  only for the development host.
- **v1.1 release notes:** finalized (draft label and pre-tag checklist removed, published release linked, dated
  correction note).

## Packaging

The three project packages (`warehouse_bringup`, `warehouse_gazebo`, `warehouse_perception`) now carry version
**1.1.1** in `package.xml` and `setup.py`. Their manifests were not incremented during v1.1 (they said 1.0.0);
from now on, project package versions track repository releases. For `warehouse_gazebo` and
`warehouse_perception` this is the only change.

## Unchanged

- Nav2 parameters: `burger_cam.yaml` sha256 `cb66b92c…`, as in every validation run. Its outdated comment about
  the wide-angle camera is left as is, because that file is outside this patch.
- Map, stations, camera model, launch files, detector logic, CI workflow, behaviour tree, controller tuning.
- `nav2_supervision.py` changes only in `ActionActivityTracker` (goal-id tracking); `MotionTracker` is unchanged.
- The `v1.1` tag and its archive.
