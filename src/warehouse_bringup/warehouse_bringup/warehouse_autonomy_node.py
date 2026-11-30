#!/usr/bin/env python3
"""
Warehouse inspection mission: navigate to each station, verify its ArUco marker.

Design
------
* One state machine, driven by a timer on the steady (wall) clock, so the
  watchdogs keep working when the simulation clock stalls. Mission waits
  (start delay, verification window, holds, navigation timeout) are measured
  on the node clock, i.e. in simulation time with use_sim_time:=true.
  Communication watchdogs (Nav2 startup, goal acceptance, cancel
  confirmation, readiness, /clock stall) are measured in wall time.
* Before every goal (first attempt and retries), a readiness gate requires:
  the NavigateToPose server is discovered, bt_navigator reports ACTIVE, no
  Nav2 action server (navigate_to_pose, follow_path, spin, ...) reports an
  active goal, and odometry shows the robot stationary. One goal at a time;
  responses from stale or abandoned goals are ignored, and late-accepted
  goals are canceled.
* A navigation that exceeds nav_timeout is canceled, and the mission halts.
  An aborted navigation is retried up to nav_retries times, and only via the
  readiness gate. The gate also requires that follow_path was observed active
  during the failed attempt, so a retry is never sent while an orphaned
  controller goal may still be driving. If no such activity is seen and every
  monitored action reports idle, the gate stops waiting after
  retry_evidence_grace and halts instead of holding until gate_timeout.
* After NavigateToPose succeeds, the station is verified only once the robot
  is physically settled: fresh, finite odometry below settle tolerances held
  continuously for settle_hold (simulation time). Goal acceptance is not
  treated as settling. Marker evidence must then come from a camera image
  captured after settling (its acquisition stamp, from
  /warehouse/marker_detections), no older than marker_max_age, no more than
  marker_future_tolerance ahead of the node clock, and contain the expected ID
  while the robot is still stationary. Settling plus verification are bounded
  by one per-station deadline. Both the image acquisition and the callback's
  judgment must precede the earlier of the verification and station deadlines
  (marker_evidence_rejection()); a confirmation judged in time is committed by
  the next tick unless the station deadline has expired by then.
* Mission success is reported only after a final check (final_check_timeout,
  sim): the robot settled, no Nav2 goal active, and every monitored action
  status publisher still the single one recorded when the last goal was sent.
  Otherwise the mission finishes with failures.
* After a halt the node observes odometry and Nav2 action status for a short
  window and reports whether a stop was verified. This is passive monitoring
  only: the node never publishes velocity commands, and it is not a safety
  controller.

Process exit code: 0 = all tasks succeeded, 1 = finished with failed tasks,
2 = mission halted, 3 = mission not started (startup failure),
130 = interrupted.
"""

from fractions import Fraction
import math
import signal
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from rclpy.signals import SignalHandlerOptions

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray

from warehouse_bringup.nav2_supervision import ActionActivityTracker, MotionTracker
# Map-frame station goals, derived from world-frame approach poses (see stations.py).
from warehouse_bringup.stations import WAYPOINTS

EXIT_SUCCESS = 0
EXIT_FAILURES = 1
EXIT_HALTED = 2
EXIT_NOT_STARTED = 3
EXIT_INTERRUPTED = 130

# Mission states
STARTUP = 'STARTUP'
START_DELAY = 'START_DELAY'
GATE = 'GATE'
AWAIT_RESPONSE = 'AWAIT_RESPONSE'
NAVIGATING = 'NAVIGATING'
SETTLING = 'SETTLING'
CANCELING = 'CANCELING'
VERIFYING = 'VERIFYING'
TASK_HOLD = 'TASK_HOLD'
FINAL_CHECK = 'FINAL_CHECK'
PAUSE = 'PAUSE'
RETRY_PAUSE = 'RETRY_PAUSE'
HALT_OBSERVE = 'HALT_OBSERVE'
FINISHED = 'FINISHED'

TICK_PERIOD_SEC = 0.1
NS = 1_000_000_000

DEFAULT_MONITORED_ACTIONS = [
    'navigate_to_pose', 'follow_path', 'compute_path_to_pose',
    'spin', 'backup', 'wait', 'drive_on_heading', 'assisted_teleop',
]


def yaw_to_quaternion(yaw_deg):
    yaw_rad = math.radians(yaw_deg)
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def seconds_to_limit_ns(seconds):
    """
    Convert a time limit in seconds to whole nanoseconds without rounding it upward.

    Returns None for +inf (no limit). For a finite value, returns floor(seconds * 1e9) computed
    exactly from the double (any size): for an integer age, age <= seconds * 1e9 holds exactly when
    age <= that floor. NaN and -inf are refused (ValueError).
    """
    if seconds == math.inf:
        return None
    if not math.isfinite(seconds):
        raise ValueError(f'time limit must be a number or +inf (got {seconds!r})')
    return math.floor(Fraction(seconds) * NS)


def marker_evidence_rejection(*, stamp_ns, judged_ns, window_start_ns, deadline_ns,
                              max_age_ns, future_tolerance_ns, ids, expected_id, stationary):
    """
    Judge one stamped marker observation; return None to accept it, else the rejection reason.

    All times are integer nanoseconds on the node clock (simulation time with use_sim_time).
    stamp_ns is the image's acquisition stamp, judged_ns the node-clock time at which this
    callback judges it, and deadline_ns the earlier of the verification and station deadlines.
    max_age_ns None means no age limit (marker_max_age = +inf).
    The observation is accepted only if:
      * window_start_ns <= stamp_ns < deadline_ns (acquired inside the verification window),
      * judged_ns < deadline_ns (judged before the deadline),
      * -future_tolerance_ns <= judged_ns - stamp_ns <= max_age_ns,
      * expected_id is among ids, and the robot is stationary at judgment.
    """
    if stamp_ns <= 0:
        return 'unstamped'
    if stamp_ns < window_start_ns:
        return 'captured before verification window'
    if judged_ns >= deadline_ns:
        return 'judged at or after verification deadline'
    if stamp_ns >= deadline_ns:
        return 'captured at or after verification deadline'
    age_ns = judged_ns - stamp_ns
    if max_age_ns is not None and age_ns > max_age_ns:
        return 'too old'
    if -age_ns > future_tolerance_ns:
        return 'captured in the future'
    if not ids:
        return 'no marker'
    if expected_id not in ids:
        return 'wrong id'
    if not stationary:
        return 'robot not stationary'
    return None


class WarehouseAutonomy(Node):

    def __init__(self, **node_kwargs):
        super().__init__('warehouse_autonomy', **node_kwargs)

        p = self.declare_parameter
        # Mission waits: simulation time when use_sim_time is true.
        self.start_delay = p('start_delay', 10.0).value
        self.verify_timeout = p('verify_timeout', 15.0).value
        self.task_hold = p('task_hold', 3.0).value
        self.inter_goal_pause = p('inter_goal_pause', 2.0).value
        self.retry_pause = p('retry_pause', 3.0).value
        self.nav_timeout = p('nav_timeout', 300.0).value
        self.stop_hold = p('stop_hold', 1.0).value
        self.nav_retries = p('nav_retries', 1).value
        # Watchdogs: wall-clock time, independent of /clock.
        self.startup_timeout = p('startup_timeout', 180.0).value
        self.gate_timeout = p('gate_timeout', 120.0).value
        self.goal_response_timeout = p('goal_response_timeout', 20.0).value
        self.cancel_timeout = p('cancel_timeout', 10.0).value
        self.clock_stall_timeout = p('clock_stall_timeout', 15.0).value
        self.retry_evidence_grace = p('retry_evidence_grace', 5.0).value
        self.halt_observe_timeout = p('halt_observe_timeout', 15.0).value
        self.odom_max_age = p('odom_max_age', 2.0).value
        # Supervision inputs.
        self.check_lifecycle = p('check_lifecycle', True).value
        self.lifecycle_node = p('lifecycle_node', 'bt_navigator').value
        self.monitored_actions = p('monitored_actions', DEFAULT_MONITORED_ACTIONS).value
        odom_topic = p('odom_topic', '/odom').value
        linear_tol = p('stop_linear_tolerance', 0.01).value
        angular_tol = p('stop_angular_tolerance', 0.02).value
        # Station settling and marker evidence (Phase 6). Thresholds from Phase 5 recordings:
        # at rest |v| <= 1.0 mm/s and |w| <= 0.35 mrad/s; with these thresholds all 35 recorded
        # arrivals settled within 1.62 s sim of goal acceptance (median 0.84 s).
        settle_linear_tol = p('settle_linear_tolerance', 0.005).value
        settle_angular_tol = p('settle_angular_tolerance', 0.01).value
        self.settle_hold = p('settle_hold', 0.5).value
        self.settle_timeout = p('settle_timeout', 10.0).value
        self.marker_max_age = p('marker_max_age', 1.0).value
        # v1.1.1: how far an image's acquisition stamp may lie ahead of this node's clock. Gazebo
        # publishes /clock at 10 Hz sim, so the node's clock can trail a fresh image stamp by up to
        # about one clock period; 0.2 s sim allows two. It accommodates the observed clock
        # granularity; it is not a guaranteed clock-synchronization bound. It is declared as a
        # double; rclpy rejects overrides of any other type (string, bool, integer, array) with
        # InvalidParameterTypeException, so checking finiteness and sign is sufficient. It is
        # read once at startup.
        self.marker_future_tolerance = p('marker_future_tolerance', 0.2).value
        if not (math.isfinite(self.marker_future_tolerance) and self.marker_future_tolerance >= 0):
            raise ValueError(
                'marker_future_tolerance must be a finite, nonnegative number of seconds '
                f'(got {self.marker_future_tolerance!r})')
        # Exact integer-nanosecond limits for marker_evidence_rejection(), never rounded upward:
        # marker_max_age = +inf means no age limit; NaN or -inf is refused here at startup.
        try:
            self.marker_max_age_ns = seconds_to_limit_ns(self.marker_max_age)
        except ValueError as exc:
            raise ValueError(f'marker_max_age: {exc}') from None
        self.marker_future_tolerance_ns = seconds_to_limit_ns(self.marker_future_tolerance)
        # Simulation time: the final check runs on the node clock (set_sim_deadline).
        self.final_check_timeout = p('final_check_timeout', 10.0).value

        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)

        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle_client = self.create_client(
            GetState, f'/{self.lifecycle_node}/get_state')

        self.activity = ActionActivityTracker()
        self.motion = MotionTracker(linear_tol, angular_tol, self.odom_max_age)
        # Same helper, stricter thresholds: physical settling at a station.
        self.settle_motion = MotionTracker(
            settle_linear_tol, settle_angular_tol, self.odom_max_age)

        self.create_subscription(
            Detection2DArray, '/warehouse/marker_detections', self.marker_detections_cb, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.attempt_publishers = {}
        for action in self.monitored_actions:
            self.create_subscription(
                GoalStatusArray, f'/{action}/_action/status',
                lambda msg, name=action: self.activity.update(name, msg.status_list),
                qos_profile_action_status_default)

        self.waypoints = [dict(wp) for wp in WAYPOINTS]
        self.current_index = 0
        self.successful_tasks = 0
        self.failed_tasks = 0
        self.nav_attempt = 0

        self.last_marker_id = None
        self.marker_confirmed = False
        self.confirmed_marker_id = None
        self.verify_window_start_ns = None
        self.verify_deadline_ns = None
        self.confirmed_judged_ns = None
        self.station_deadline = None
        self.arrival_sim_ns = None
        self.marker_rejections = {}
        self.confirmed_detail = ''
        self.completion_confirmed = True
        self.final_check_start_ns = None
        # One record per station visit: timing of settling and of the accepted marker evidence.
        self.station_records = []

        # Goal bookkeeping: one goal at a time, identified by goal_seq.
        self.goal_seq = 0
        self.goal_handle = None
        self.goal_active = False
        self.goal_pending = False
        self.cancel_requested = False
        self.require_controller_evidence = False
        self.step_dispatched = False
        self.goals_sent = 0

        self.lifecycle_state = None
        self.lifecycle_label = 'unknown'
        self.lifecycle_result_wall = 0
        self.lifecycle_query_wall = 0
        self.lifecycle_future = None

        self.state = STARTUP
        self.sim_deadline = None
        self.wall_deadline = self.wall_ns() + int(self.startup_timeout * NS)
        self.state_entered_wall = self.wall_ns()
        self.last_wait_log_wall = 0
        self.last_sim_ns = None
        self.last_sim_change_wall = None
        self.exit_code = None
        # Outcome, for reporting and tests.
        self.unattempted_tasks = None
        self.halt_reason = None
        self.stop_verified = None

        if not self.use_sim_time:
            self.get_logger().warn(
                'use_sim_time is false: mission waits use wall-clock time. '
                'Run with --ros-args -p use_sim_time:=true in simulation.')

        self.get_logger().info('Warehouse autonomy workflow manager started.')
        self.get_logger().info(
            'Verification configuration (s, node clock): '
            f'settle_hold={self.settle_hold:g}, settle_timeout={self.settle_timeout:g}, '
            f'verify_timeout={self.verify_timeout:g}, marker_max_age={self.marker_max_age:g}, '
            f'marker_future_tolerance={self.marker_future_tolerance:g}, '
            f'final_check_timeout={self.final_check_timeout:g}')
        self.get_logger().info('Waiting for Nav2 action server...')

        self.timer = self.create_timer(TICK_PERIOD_SEC, self.tick, clock=self.steady)

    # ------------------------------------------------------------- clocks

    def wall_ns(self):
        return self.steady.now().nanoseconds

    def sim_now(self):
        return self.get_clock().now()

    def clock_valid(self):
        # With use_sim_time, the clock reads zero until the first /clock message.
        return self.sim_now().nanoseconds > 0

    def set_sim_deadline(self, seconds):
        self.sim_deadline = self.sim_now() + Duration(seconds=float(seconds))

    def sim_deadline_passed(self):
        return self.sim_deadline is not None and self.sim_now() >= self.sim_deadline

    def set_wall_deadline(self, seconds):
        self.wall_deadline = self.wall_ns() + int(seconds * NS)

    def wall_deadline_passed(self):
        return self.wall_deadline is not None and self.wall_ns() >= self.wall_deadline

    def enter(self, state):
        self.state = state
        self.state_entered_wall = self.wall_ns()
        self.last_wait_log_wall = self.state_entered_wall

    @property
    def finished(self):
        return self.exit_code is not None

    @property
    def wp(self):
        return self.waypoints[self.current_index]

    # ---------------------------------------------------------- callbacks

    def marker_detections_cb(self, msg):
        """Judge one camera image's marker observations against the verification window."""
        ids = []
        for det in msg.detections:
            try:
                ids.append(int(det.id))
            except ValueError:
                continue
        if ids:
            self.last_marker_id = ids[0]
        if self.state != VERIFYING or self.marker_confirmed:
            return
        stamp_ns = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
        now_ns = self.sim_now().nanoseconds
        expected = self.wp['marker_id']
        deadline_ns = self.verification_deadline_ns()
        if deadline_ns is None:
            reason = 'verification deadline unavailable'
        else:
            reason = marker_evidence_rejection(
                stamp_ns=stamp_ns, judged_ns=now_ns,
                window_start_ns=self.verify_window_start_ns, deadline_ns=deadline_ns,
                max_age_ns=self.marker_max_age_ns,
                future_tolerance_ns=self.marker_future_tolerance_ns,
                ids=ids, expected_id=expected, stationary=self.settled_now())
        if reason is None:
            # Latch the confirming observation and its judgment time: later detections must not
            # change what the success log reports, and tick_verifying() commits it only if the
            # station deadline has not expired by then.
            self.confirmed_marker_id = expected
            self.marker_confirmed = True
            self.confirmed_judged_ns = now_ns
            rec = self.station_records[-1]
            rec['evidence_stamp_ns'], rec['confirmed_ns'] = stamp_ns, now_ns
            self.confirmed_detail = (
                f'image age {(now_ns - stamp_ns) / 1e6:.0f} ms, captured '
                f'{(stamp_ns - self.verify_window_start_ns) / 1e9:.2f} s after settling, '
                f'frame {msg.header.frame_id or "?"}')
            return
        self.marker_rejections[reason] = self.marker_rejections.get(reason, 0) + 1

    def odom_cb(self, msg):
        twist = msg.twist.twist
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * NS + stamp.nanosec
        if stamp_ns <= 0 or abs(self.sim_now().nanoseconds - stamp_ns) > self.odom_max_age * NS:
            self.motion.reset_hold()
            self.settle_motion.reset_hold()
            return
        wall = self.wall_ns()
        self.motion.update(twist.linear.x, twist.linear.y, twist.angular.z, stamp_ns, wall)
        self.settle_motion.update(twist.linear.x, twist.linear.y, twist.angular.z, stamp_ns, wall)

    def poll_lifecycle(self):
        if not self.check_lifecycle:
            return
        now = self.wall_ns()
        if self.lifecycle_future is not None:
            if now - self.lifecycle_query_wall > 2 * NS:
                self.lifecycle_future = None  # unanswered; ask again
            return
        if now - self.lifecycle_query_wall < NS:
            return
        self.lifecycle_query_wall = now
        if not self.lifecycle_client.service_is_ready():
            self.lifecycle_state = None
            self.lifecycle_label = 'service unavailable'
            self.lifecycle_result_wall = now
            return
        self.lifecycle_future = self.lifecycle_client.call_async(GetState.Request())
        self.lifecycle_future.add_done_callback(self.lifecycle_cb)

    def lifecycle_cb(self, future):
        if future is not self.lifecycle_future:
            return
        self.lifecycle_future = None
        try:
            state = future.result().current_state
        except Exception as exc:
            self.lifecycle_state = None
            self.lifecycle_label = f'query error: {exc}'
        else:
            self.lifecycle_state = state.id
            self.lifecycle_label = state.label
        self.lifecycle_result_wall = self.wall_ns()

    def lifecycle_active(self, since_wall=0):
        if not self.check_lifecycle:
            return True
        return (self.lifecycle_state == LifecycleState.PRIMARY_STATE_ACTIVE and
                self.lifecycle_result_wall >= since_wall and
                self.wall_ns() - self.lifecycle_result_wall < 3 * NS)

    # --------------------------------------------------------------- tick

    def tick(self):
        if self.finished:
            return
        self.poll_lifecycle()
        if self.check_clock_stall():
            return

        handler = {
            STARTUP: self.tick_startup,
            START_DELAY: self.tick_start_delay,
            GATE: self.tick_gate,
            AWAIT_RESPONSE: self.tick_await_response,
            NAVIGATING: self.tick_navigating,
            SETTLING: self.tick_settling,
            CANCELING: self.tick_canceling,
            VERIFYING: self.tick_verifying,
            TASK_HOLD: self.tick_task_hold,
            FINAL_CHECK: self.tick_final_check,
            PAUSE: self.tick_pause,
            RETRY_PAUSE: self.tick_retry_pause,
            HALT_OBSERVE: self.tick_halt_observe,
        }.get(self.state)
        if handler:
            handler()

    def check_clock_stall(self):
        """Halt if simulation time stops advancing during the mission."""
        if not self.use_sim_time or self.state in (STARTUP, HALT_OBSERVE, FINISHED):
            return False
        sim = self.sim_now().nanoseconds
        wall = self.wall_ns()
        if self.last_sim_ns is not None and sim < self.last_sim_ns:
            self.halt('Simulation clock moved backwards')
            return True
        if sim != self.last_sim_ns or self.last_sim_change_wall is None:
            self.last_sim_ns = sim
            self.last_sim_change_wall = wall
            return False
        if wall - self.last_sim_change_wall > self.clock_stall_timeout * NS:
            self.halt(
                f'Simulation clock stalled: /clock did not advance for '
                f'{self.clock_stall_timeout:g} s (wall)')
            return True
        return False

    def log_waiting(self, what):
        now = self.wall_ns()
        if now - self.last_wait_log_wall >= 10 * NS:
            self.last_wait_log_wall = now
            self.get_logger().warn(f'Still waiting ({self.state}): {what}')

    def tick_startup(self):
        unmet = []
        if not self.clock_valid():
            unmet.append('no /clock received')
        if not self.navigator.server_is_ready():
            unmet.append('navigate_to_pose action server not available')
        if not self.lifecycle_active():
            unmet.append(f'{self.lifecycle_node} not ACTIVE ({self.lifecycle_label})')
        if not unmet:
            self.get_logger().info(
                f'Nav2 is ready. Starting warehouse mission in {self.start_delay:g} seconds...')
            self.enter(START_DELAY)
            self.set_sim_deadline(self.start_delay)
        elif self.wall_deadline_passed():
            self.not_started(
                f'Nav2 not ready after {self.startup_timeout:g} s (wall): ' + '; '.join(unmet))
        else:
            self.log_waiting('; '.join(unmet))

    def tick_start_delay(self):
        if self.sim_deadline_passed():
            self.enter_gate(retry=False)

    # --------------------------------------------------------------- gate

    def enter_gate(self, retry):
        self.gate_retry = retry
        self.enter(GATE)
        self.set_wall_deadline(self.gate_timeout)

    def status_publishers(self):
        return {
            name: tuple(sorted(bytes(info.endpoint_gid) for info in
                               self.get_publishers_info_by_topic(f'/{name}/_action/status')))
            for name in self.monitored_actions
        }

    def publisher_problems(self, publishers):
        """
        List monitored status publishers that are missing or have changed.

        Used by both the readiness gate and halt observation: it says nothing
        about an earlier navigation attempt.
        """
        reasons = []
        for name, identities in publishers.items():
            if len(identities) != 1:
                reasons.append(f'expected one {name} status publisher, found {len(identities)}')
            elif self.attempt_publishers and identities != self.attempt_publishers.get(name):
                reasons.append(f'{name} status publisher changed during mission')
        return reasons

    def retry_evidence_missing(self):
        """Report whether an abort retry still lacks observed controller activity."""
        return (self.require_controller_evidence and
                not self.activity.saw_activity('follow_path'))

    def gate_problems(self, publishers):
        """Readiness problems: publisher identity plus abort-retry evidence."""
        reasons = self.publisher_problems(publishers)
        if self.retry_evidence_missing():
            reasons.append('controller activity for this attempt was not observed')
        return reasons

    def gate_unmet(self):
        """List the readiness conditions that are not yet satisfied."""
        unmet = []
        wall = self.wall_ns()
        if not self.navigator.server_is_ready():
            unmet.append('navigate_to_pose action server not available')
        if not self.lifecycle_active(since_wall=self.state_entered_wall):
            unmet.append(f'{self.lifecycle_node} not confirmed ACTIVE ({self.lifecycle_label})')
        publishers = self.status_publishers()
        unmet.extend(self.gate_problems(publishers))
        active = self.activity.active_actions()
        if active or self.goal_active:
            names = dict(active)
            if self.goal_active:
                names.setdefault('navigate_to_pose', 1)
            unmet.append('Nav2 goals still active: ' +
                         ', '.join(f'{k}({v})' for k, v in sorted(names.items())))
        if not self.motion.fresh(wall, self.odom_max_age):
            unmet.append('no recent odometry')
        elif not self.motion.stationary_for_sim(self.sim_now().nanoseconds, self.stop_hold):
            unmet.append(f'robot not stationary for {self.stop_hold:g} s')
        if not unmet:
            self.attempt_publishers = publishers
        return unmet

    def tick_gate(self):
        unmet = self.gate_unmet()
        if not unmet:
            self.send_goal()
        elif (self.retry_evidence_missing() and self.activity.idle() and
                self.wall_ns() - self.state_entered_wall >
                self.retry_evidence_grace * NS):
            self.halt(
                'Controller activity was not observed within the retry evidence '
                'grace period; retry withheld '
                f'(waited {self.retry_evidence_grace:g} s wall): ' + '; '.join(unmet))
        elif self.wall_deadline_passed():
            self.halt(
                f"Readiness check failed before navigating to {self.wp['name']} "
                f'(waited {self.gate_timeout:g} s wall): ' + '; '.join(unmet))
        else:
            self.log_waiting('; '.join(unmet))

    # --------------------------------------------------------- navigation

    def send_goal(self):
        wp = self.wp
        retry = self.gate_retry
        self.nav_attempt = self.nav_attempt + 1 if retry else 1

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.sim_now().to_msg()
        pose.pose.position.x = wp['x']
        pose.pose.position.y = wp['y']
        qz, qw = yaw_to_quaternion(wp['yaw'])
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        if retry:
            self.get_logger().warn(
                f"RETRYING navigation to {wp['name']} "
                f'(attempt {self.nav_attempt}/{self.nav_retries + 1})')
        else:
            self.get_logger().info('----------------------------------------')
            self.get_logger().info(
                f'MISSION STEP {self.current_index + 1}/{len(self.waypoints)}')
        self.get_logger().info(
            f"Navigating to {wp['name']}: x={wp['x']}, y={wp['y']}, yaw={wp['yaw']} deg")

        self.goal_seq += 1
        self.goals_sent += 1
        self.goal_pending = True
        self.step_dispatched = True
        self.cancel_requested = False
        self.activity.begin_attempt()
        self.require_controller_evidence = False
        seq = self.goal_seq
        self.goal_handle = None
        self.enter(AWAIT_RESPONSE)
        self.set_wall_deadline(self.goal_response_timeout)
        try:
            future = self.navigator.send_goal_async(goal_msg)
        except Exception as exc:
            self.halt(f'Goal request error: {exc}')
            return
        future.add_done_callback(lambda f: self.goal_response_callback(f, seq))

    def goal_response_callback(self, future, seq):
        try:
            goal_handle = future.result()
        except Exception as exc:
            if seq == self.goal_seq and self.state == AWAIT_RESPONSE:
                self.halt(f'Goal response error: {exc}')
            return

        if seq != self.goal_seq or self.state not in (AWAIT_RESPONSE, HALT_OBSERVE):
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        self.goal_pending = False
        if not goal_handle.accepted:
            self.halt('Goal rejected by Nav2')
            return

        self.get_logger().info('Goal accepted by Nav2.')
        self.goal_handle = goal_handle
        self.goal_active = True
        if self.state == HALT_OBSERVE:
            self.request_cancel()
        else:
            self.enter(NAVIGATING)
            self.set_sim_deadline(self.nav_timeout)
        try:
            result = goal_handle.get_result_async()
        except Exception as exc:
            self.halt(f'Navigation result request failed: {exc}')
            return
        result.add_done_callback(lambda f: self.goal_result_callback(f, seq))

    def tick_await_response(self):
        if self.wall_deadline_passed():
            self.halt(
                f'No goal response from Nav2 within {self.goal_response_timeout:g} s (wall); '
                'goal state unknown')

    def request_cancel(self):
        if self.goal_active and self.goal_handle is not None and not self.cancel_requested:
            self.cancel_requested = True
            try:
                self.goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().error(f'Cancel request failed: {exc}')

    def tick_navigating(self):
        if self.sim_deadline_passed():
            self.get_logger().error(
                f"Navigation to {self.wp['name']} exceeded {self.nav_timeout:g} s; "
                'requesting cancel.')
            self.enter(CANCELING)
            self.set_wall_deadline(self.cancel_timeout)
            self.request_cancel()

    def tick_canceling(self):
        if self.wall_deadline_passed():
            self.halt(
                f"Navigation to {self.wp['name']} timed out and the cancel was not "
                f'confirmed within {self.cancel_timeout:g} s (wall)')

    def goal_result_callback(self, future, seq):
        if seq != self.goal_seq:
            return
        try:
            status = future.result().status
        except Exception as exc:
            self.halt(f'Navigation result error: {exc}')
            return

        if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                          GoalStatus.STATUS_CANCELED):
            self.halt(f'Navigation result has no terminal status: {status}')
            return
        self.goal_active = False
        if self.state not in (NAVIGATING, CANCELING):
            return
        wp = self.wp
        if self.state == CANCELING:
            self.halt(
                f"Navigation to {wp['name']} timed out after {self.nav_timeout:g} s "
                f'(goal ended with status {status} after cancel)')
            return

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.require_controller_evidence = status == GoalStatus.STATUS_ABORTED
            self.get_logger().error(f"Navigation FAILED for {wp['name']} (status: {status})")
            if status == GoalStatus.STATUS_ABORTED and self.nav_attempt <= self.nav_retries:
                self.motion.reset_hold()
                self.enter(RETRY_PAUSE)
                self.set_sim_deadline(self.retry_pause)
                return
            self.halt(
                f"Navigation ended at {wp['name']} "
                f'(status: {status}, attempts: {self.nav_attempt})')
            return

        self.get_logger().info(f"ARRIVED: {wp['name']}")
        self.start_settling()

    def tick_retry_pause(self):
        if self.sim_deadline_passed():
            self.enter_gate(retry=True)

    # ------------------------------------------------------- verification

    def settled_now(self, hold_sec=0.0, since_ns=None):
        """
        Fresh odometry, stationary under the settle thresholds for hold_sec (sim).

        With since_ns, only stationarity observed at or after since_ns counts, and it must be
        backed by an odometry message stamped at least hold_sec after since_ns: stillness seen
        before the goal succeeded (for example at the readiness gate) never counts as settling.
        """
        m = self.settle_motion
        if not m.fresh(self.wall_ns(), self.odom_max_age) or m.stationary_since_sim_ns is None:
            return False
        if since_ns is None:
            return m.stationary_for_sim(self.sim_now().nanoseconds, hold_sec)
        start = max(m.stationary_since_sim_ns, since_ns)
        end = min(self.sim_now().nanoseconds, m.last_msg_sim_ns)
        return end - start >= hold_sec * NS

    def station_deadline_passed(self):
        return self.station_deadline is not None and self.sim_now() >= self.station_deadline

    def verification_deadline_ns(self):
        """
        Return the earlier of the verification and station deadlines (ns), or None.

        Both are set whenever the mission is VERIFYING. If either is missing, None is returned and
        the evidence is rejected (fail closed) instead of being judged against one deadline only.
        """
        if self.verify_deadline_ns is None or self.station_deadline is None:
            return None
        return min(self.verify_deadline_ns, self.station_deadline.nanoseconds)

    def start_settling(self):
        self.arrival_sim_ns = self.sim_now().nanoseconds
        self.station_records.append({'name': self.wp['name'], 'arrival_ns': self.arrival_sim_ns,
                                     'settled_ns': None, 'window_start_ns': None,
                                     'evidence_stamp_ns': None, 'confirmed_ns': None,
                                     'outcome': None, 'rejections': {}})
        self.station_deadline = self.sim_now() + Duration(
            seconds=float(self.settle_timeout + self.verify_timeout))
        self.enter(SETTLING)
        self.set_sim_deadline(self.settle_timeout)

    def tick_settling(self):
        if self.settled_now(self.settle_hold, since_ns=self.arrival_sim_ns):
            self.get_logger().info(
                f"SETTLED: {self.wp['name']} "
                f'{(self.sim_now().nanoseconds - self.arrival_sim_ns) / 1e9:.2f} s after goal '
                f'success (stationary for {self.settle_hold:g} s after success)')
            self.start_verification()
        elif self.sim_deadline_passed() or self.station_deadline_passed():
            last = self.settle_motion.last_msg_sim_ns
            if not self.settle_motion.fresh(self.wall_ns(), self.odom_max_age):
                why = 'no recent odometry'
            elif last is None or self.sim_now().nanoseconds - last > 0.5 * NS:
                why = 'odometry not updating'
            else:
                why = 'robot did not remain stationary'
            self.task_failed(f'STATION SETTLE FAILED: {self.wp["name"]}: {why} within '
                             f'{self.settle_timeout:g} s')

    def start_verification(self):
        wp = self.wp
        if wp['marker_id'] is None:
            self.get_logger().info('No visual marker required for this waypoint.')
            self.on_verified()
            return
        self.get_logger().info(f"Looking for ArUco marker ID {wp['marker_id']}...")
        # Only images captured after the robot settled count.
        self.marker_confirmed = False
        self.confirmed_marker_id = None
        self.confirmed_judged_ns = None
        self.confirmed_detail = ''
        self.marker_rejections = {}
        self.verify_window_start_ns = self.sim_now().nanoseconds
        if self.station_records:
            self.station_records[-1]['settled_ns'] = self.verify_window_start_ns
            self.station_records[-1]['window_start_ns'] = self.verify_window_start_ns
            self.station_records[-1]['rejections'] = self.marker_rejections
        self.enter(VERIFYING)
        self.set_sim_deadline(self.verify_timeout)
        self.verify_deadline_ns = self.sim_deadline.nanoseconds

    def tick_verifying(self):
        wp = self.wp
        if self.marker_confirmed:
            # The evidence was judged before both deadlines (marker_detections_cb). This tick may
            # run after the verification deadline, but success is never committed at or after
            # the station deadline.
            if self.station_deadline_passed():
                judged_s = (self.confirmed_judged_ns - self.verify_window_start_ns) / 1e9
                self.get_logger().error(
                    f'Marker evidence judged {judged_s:.2f} s after settling, but the station '
                    'deadline expired before it was committed')
                self.task_failed(
                    f"VISION VERIFICATION FAILED: {wp['name']}: station deadline expired")
                return
            self.get_logger().info(
                f"Correct marker detected: expected={wp['marker_id']}, "
                f'detected={self.confirmed_marker_id} ({self.confirmed_detail})')
            self.on_verified()
        elif not self.settled_now():
            # Moving again: evidence from this window no longer describes the stop.
            self.get_logger().warn(f"Robot moved during verification at {wp['name']}; re-settling")
            self.enter(SETTLING)
            self.set_sim_deadline(self.settle_timeout)
            if self.station_deadline_passed():
                self.task_failed(f"STATION SETTLE FAILED: {wp['name']}: moved during verification")
        elif self.sim_deadline_passed() or self.station_deadline_passed():
            rejected = ', '.join(f'{k}: {v}' for k, v in sorted(self.marker_rejections.items()))
            self.get_logger().error(
                f"Marker verification timeout: expected={wp['marker_id']}, "
                f'last_detected={self.last_marker_id}; rejected observations: '
                f'{rejected or "none received"}')
            self.task_failed(f"VISION VERIFICATION FAILED: {wp['name']}")

    def task_failed(self, message):
        self.get_logger().error(message)
        if self.station_records:
            self.station_records[-1]['outcome'] = message
        self.failed_tasks += 1
        self.station_deadline = None
        self.verify_deadline_ns = None
        self.enter(PAUSE)
        self.set_sim_deadline(self.inter_goal_pause)

    def on_verified(self):
        self.station_deadline = None
        self.verify_deadline_ns = None
        if self.station_records:
            self.station_records[-1]['outcome'] = 'verified'
        self.get_logger().info(f"VISION VERIFIED: {self.wp['name']}")
        self.get_logger().info(f"TASK: {self.wp['task']}")
        self.enter(TASK_HOLD)
        self.set_sim_deadline(self.task_hold)

    def tick_task_hold(self):
        if self.sim_deadline_passed():
            self.get_logger().info(f"TASK COMPLETE: {self.wp['name']}")
            self.successful_tasks += 1
            self.enter(PAUSE)
            self.set_sim_deadline(self.inter_goal_pause)

    def tick_pause(self):
        if self.sim_deadline_passed():
            self.current_index += 1
            self.step_dispatched = False
            if self.current_index >= len(self.waypoints):
                self.finish_mission()
            else:
                self.enter_gate(retry=False)

    # ------------------------------------------------------------- ending

    def log_summary(self, log_fn, unattempted):
        self.unattempted_tasks = unattempted
        log_fn(f'Total mission steps: {len(self.waypoints)}')
        log_fn(f'Successful tasks: {self.successful_tasks}')
        log_fn(f'Failed tasks: {self.failed_tasks}')
        log_fn(f'Unattempted tasks: {unattempted}')
        log_fn('========================================')

    def finish_mission(self):
        if self.failed_tasks == 0 and self.successful_tasks == len(self.waypoints):
            self.final_check_start_ns = self.sim_now().nanoseconds   # fresh evidence only
            self.enter(FINAL_CHECK)
            self.set_sim_deadline(self.final_check_timeout)
            return
        self.report_finished()

    def final_check_unmet(self):
        unmet = []
        if not self.settle_motion.fresh(self.wall_ns(), self.odom_max_age):
            unmet.append('no recent odometry')
        elif not self.settled_now(self.settle_hold, since_ns=self.final_check_start_ns):
            unmet.append(f'robot not stationary for {self.settle_hold:g} s')
        active = self.activity.active_actions()
        if active or self.goal_active or self.goal_pending:
            unmet.append('Nav2 goals still active: ' + ', '.join(sorted(active)) if active
                         else 'navigation goal outcome unresolved')
        # v1.1.1: the last status seen from an action server only describes it while the same
        # single publisher still exists. A missing, replaced or duplicated status publisher means
        # the idle report above cannot be attributed to the server the mission used. Identity does
        # not prove the status is fresh, and none of this is a hardware safety check.
        unmet.extend(self.publisher_problems(self.status_publishers()))
        return unmet

    def tick_final_check(self):
        unmet = self.final_check_unmet()
        if not unmet:
            self.get_logger().info('FINAL CHECK: robot stationary and Nav2 idle.')
            self.report_finished()
        elif self.sim_deadline_passed():
            self.get_logger().error(
                f'FINAL CHECK FAILED after {self.final_check_timeout:g} s: ' + '; '.join(unmet))
            self.completion_confirmed = False
            self.report_finished()

    def report_finished(self):
        log = self.get_logger()
        log.info('========================================')
        if (self.failed_tasks == 0 and self.successful_tasks == len(self.waypoints) and
                self.completion_confirmed):
            log.info('WAREHOUSE MISSION COMPLETE: ALL TASKS SUCCEEDED')
            self.log_summary(log.info, 0)
            self.end(EXIT_SUCCESS)
        elif not self.completion_confirmed:
            log.error('WAREHOUSE MISSION NOT CONFIRMED COMPLETE: all tasks succeeded, but the '
                      'final check (robot stationary, Nav2 idle) failed')
            self.log_summary(log.info, 0)
            self.end(EXIT_FAILURES)
        else:
            log.error(
                f'WAREHOUSE MISSION FINISHED WITH FAILURES: '
                f'{self.failed_tasks} of {len(self.waypoints)} failed')
            self.log_summary(log.info, 0)
            self.end(EXIT_FAILURES)

    def not_started(self, reason):
        log = self.get_logger()
        log.error('========================================')
        log.error(f'MISSION NOT STARTED: {reason}')
        self.log_summary(log.error, len(self.waypoints))
        self.end(EXIT_NOT_STARTED)

    def halt(self, reason):
        if self.state in (HALT_OBSERVE, FINISHED):
            return
        completed = self.successful_tasks + self.failed_tasks
        if self.step_dispatched and completed == self.current_index:
            self.failed_tasks += 1
        self.halt_reason = reason
        log = self.get_logger()
        log.error('========================================')
        log.error(f'MISSION HALTED: {reason}')
        remaining = len(self.waypoints) - self.successful_tasks - self.failed_tasks
        self.log_summary(log.error, remaining)
        log.error('No further mission goals will be sent.')
        if self.goal_active and self.goal_handle is not None:
            log.warn('A navigation goal may still be active; requesting cancel.')
            self.request_cancel()
        self.motion.reset_hold()
        self.enter(HALT_OBSERVE)
        self.set_wall_deadline(self.halt_observe_timeout)

    def tick_halt_observe(self):
        """Report whether the robot is observed stationary and Nav2 idle."""
        wall = self.wall_ns()
        odom_fresh = self.motion.fresh(wall, self.odom_max_age)
        stopped = odom_fresh and self.motion.stationary_for_wall(wall, self.stop_hold)
        active = self.activity.active_actions()
        missing = self.publisher_problems(self.status_publishers())
        idle = not (active or missing or self.goal_active or self.goal_pending)
        if stopped and idle:
            self.stop_verified = True
            self.get_logger().warn(
                'ROBOT STOP VERIFIED (odometry): stationary and no active Nav2 goals.')
            self.end(EXIT_HALTED)
        elif self.wall_deadline_passed():
            reasons = []
            if not odom_fresh:
                reasons.append('no recent odometry')
            elif not stopped:
                reasons.append('stationary odometry hold incomplete')
            if missing:
                reasons.extend(missing)
            if self.goal_pending or self.goal_active:
                reasons.append("navigation goal outcome unresolved")
            if active:
                reasons.append('Nav2 goals still active: ' + ', '.join(sorted(active)))
            self.stop_verified = False
            self.get_logger().error(
                f'ROBOT STOP NOT VERIFIED after {self.halt_observe_timeout:g} s: '
                + '; '.join(reasons))
            self.end(EXIT_HALTED)

    def end(self, code):
        self.enter(FINISHED)
        self.sim_deadline = None
        self.wall_deadline = None
        self.exit_code = code
        self.timer.cancel()

    def destroy_node(self):
        # rclpy's Node.destroy_node() does not destroy action clients.
        self.navigator.destroy()
        super().destroy_node()

    def cancel_active_goal_blocking(self, timeout_sec):
        """On interrupt: run the same bounded cleanup used after a halt."""
        self.halt('Mission interrupted')
        self.set_wall_deadline(timeout_sec)
        while rclpy.ok() and not self.finished:
            rclpy.spin_once(self, timeout_sec=TICK_PERIOD_SEC)


class _StopRequest:
    """
    SIGINT/SIGTERM only set a flag; the main loop acts on it between spin_once calls.

    Raising from the handler (the previous approach) could land anywhere in the main thread,
    including inside rclpy's C-level message take, where it surfaced as an uncaught
    RuntimeError, so the process exited 1 without canceling or observing the stop (Phase 6).
    """

    def __init__(self):
        self.signum = None

    def __call__(self, signum, frame):
        if self.signum is None:
            self.signum = signum

    @property
    def requested(self):
        return self.signum is not None


def main(args=None):
    # Keep the ROS context alive on SIGINT/SIGTERM so an active goal can be
    # canceled before exiting.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = _StopRequest()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = WarehouseAutonomy()
    exit_code = EXIT_INTERRUPTED

    try:
        while rclpy.ok() and not node.finished and not stop.requested:
            rclpy.spin_once(node, timeout_sec=TICK_PERIOD_SEC)
        if stop.requested and not node.finished:
            # Same bounded cleanup as after a halt; further signals are ignored meanwhile,
            # and the cancel and halt-observation deadlines bound how long it takes.
            node.get_logger().warn(
                f'{signal.Signals(stop.signum).name} received: stopping the mission.')
            node.cancel_active_goal_blocking(node.cancel_timeout)
        elif node.finished:
            exit_code = node.exit_code
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
