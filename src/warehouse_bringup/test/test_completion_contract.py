"""
v1.1.1 completion contract, tested deterministically on the real mission node.

The node is created without an executor; its timer is canceled, and the tests set the node clock,
the stationarity verdict and the ROS-graph publisher query directly, then call the real callbacks
and state-machine handlers. No timing depends on DDS or the scheduler.

These tests use only interfaces that also exist in v1.1, so they can run against the original
release to show which defect scenarios it fails (see docs/release/RELEASE_NOTES_v1.1.1.md).

Covered:
* F1: the final check must not confirm completion while a monitored action status publisher is
  missing, replaced or duplicated.
* F2: an observation stamped further ahead of the node clock than marker_future_tolerance is
  rejected.
* F3: acquisition and judgment must both precede the earlier of the verification and station
  deadlines; a confirmation judged in time survives a late tick, unless the station deadline has
  expired when the tick runs.
"""

import math

from action_msgs.msg import GoalInfo, GoalStatus
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from unique_identifier_msgs.msg import UUID
from vision_msgs.msg import Detection2D, Detection2DArray

from warehouse_bringup import warehouse_autonomy_node as wan

NS = wan.NS
T0 = 1000 * NS                 # node clock when verification starts
TOL = 200_000_000              # marker_future_tolerance default, ns
MAX_AGE = 1 * NS               # marker_max_age default, ns
STATION = 1                    # a waypoint that requires a marker


def make_node(**params):
    overrides = [Parameter('use_sim_time', value=True)]
    overrides += [Parameter(k, value=v) for k, v in params.items()]
    n = wan.WarehouseAutonomy(parameter_overrides=overrides)
    n.timer.cancel()
    n.clock_ns = T0
    n.sim_now = lambda: Time(nanoseconds=n.clock_ns)
    n.settled_now = lambda *args, **kwargs: True
    return n


@pytest.fixture
def node():
    rclpy.init()
    n = make_node()
    yield n
    n.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def node_with():
    """Create one node with parameter overrides (call once per test)."""
    rclpy.init()
    created = []

    def make(**params):
        created.append(make_node(**params))
        return created[-1]
    yield make
    for n in created:
        n.destroy_node()
    rclpy.shutdown()


def goal_status(goal_id, code):
    return GoalStatus(goal_info=GoalInfo(goal_id=UUID(uuid=[goal_id] + [0] * 15)), status=code)


def detections(stamp_ns, ids):
    msg = Detection2DArray()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, NS)
    msg.header.frame_id = 'camera_link'
    for marker_id in ids:
        det = Detection2D()
        det.id = str(marker_id)
        msg.detections.append(det)
    return msg


def start_verifying(n, station_deadline_ns=None):
    """Arrive, settle at once and open the verification window at T0. Return (expected, V, S)."""
    n.clock_ns = T0
    n.current_index = STATION
    n.start_settling()
    n.start_verification()
    if station_deadline_ns is not None:
        n.station_deadline = Time(nanoseconds=station_deadline_ns)
    verify_deadline = n.sim_deadline.nanoseconds
    return n.wp['marker_id'], verify_deadline, n.station_deadline.nanoseconds


def judge(n, judged_ns, stamp_ns, ids):
    n.clock_ns = judged_ns
    n.marker_detections_cb(detections(stamp_ns, ids))
    return n.marker_confirmed


def reasons(n):
    """Rejection reasons recorded for the current verification window."""
    return set(n.marker_rejections)


def tick_at(n, ns):
    n.clock_ns = ns
    n.tick_verifying()
    return n.station_records[-1]['outcome']


# ------------------------------------------------------------- defaults

def test_default_deadlines_are_documented_values(node):
    assert node.verify_timeout == 15.0
    assert node.settle_timeout == 10.0
    assert node.marker_max_age == 1.0
    assert node.final_check_timeout == 10.0


def test_final_check_timeout_is_measured_on_the_node_clock(node):
    node.successful_tasks = len(node.waypoints)
    node.current_index = len(node.waypoints) - 1
    node.finish_mission()
    assert node.state == wan.FINAL_CHECK
    assert node.sim_deadline.nanoseconds - T0 == 10 * NS


# ------------------------------------------------ F1: final check, publishers

def final_check_setup(n, current):
    """Last goal sent with one publisher per monitored action; all report idle."""
    recorded = {name: (bytes([1]),) for name in n.monitored_actions}
    n.attempt_publishers = dict(recorded)
    for name in n.monitored_actions:
        n.activity.update(name, [])
    n.settle_motion.fresh = lambda *args: True
    n.settled_now = lambda *args, **kwargs: True
    n.final_check_start_ns = T0
    n.status_publishers = lambda: current(recorded)


def test_final_check_passes_with_unchanged_publishers(node):          # positive control
    final_check_setup(node, lambda rec: dict(rec))
    assert node.final_check_unmet() == []


@pytest.mark.parametrize('case, change', [
    ('missing', lambda ids: ()),
    ('replaced', lambda ids: (bytes([2]),)),
    ('duplicated', lambda ids: ids + (bytes([3]),)),
])
def test_final_check_rejects_changed_status_publisher(node, case, change):
    def current(rec):
        out = dict(rec)
        out['spin'] = change(rec['spin'])
        return out
    final_check_setup(node, current)
    assert node.final_check_unmet(), f'final check confirmed completion with a {case} publisher'


def test_final_check_with_missing_publisher_fails_after_timeout(node):
    def current(rec):
        out = dict(rec)
        out['follow_path'] = ()
        return out
    final_check_setup(node, current)
    node.successful_tasks = len(node.waypoints)
    node.current_index = len(node.waypoints) - 1
    node.finish_mission()
    node.tick_final_check()
    assert not node.finished
    node.clock_ns = T0 + 10 * NS
    node.tick_final_check()
    assert node.completion_confirmed is False
    assert node.exit_code == wan.EXIT_FAILURES


def test_final_check_waits_for_terminal_status_after_duplicate_empty_array(node):
    # A temporary duplicate status publisher sent an empty array and disappeared again, so the
    # publisher identities are unchanged; the original server's goal is still executing.
    final_check_setup(node, lambda rec: dict(rec))
    node.activity.update('follow_path', [goal_status(7, GoalStatus.STATUS_EXECUTING)])
    node.activity.update('follow_path', [])
    assert node.final_check_unmet(), 'empty array from a duplicate erased an executing goal'
    node.activity.update('follow_path', [goal_status(7, GoalStatus.STATUS_SUCCEEDED)])
    assert node.final_check_unmet() == []


def test_final_check_still_blocks_on_an_active_goal(node):           # positive control
    final_check_setup(node, lambda rec: dict(rec))
    node.goal_active = True
    assert node.final_check_unmet()


# ------------------------------------------------------- F2: future stamps

def test_stamp_at_future_tolerance_is_accepted(node):                # positive control
    expected, _, _ = start_verifying(node)
    assert judge(node, T0 + NS, T0 + NS + TOL, [expected])


@pytest.mark.parametrize('ahead_ns, reason', [
    (TOL + 1, 'captured in the future'),
    (10 * NS, 'captured in the future'),     # far beyond the tolerance, before the deadline
    # One hour ahead is also past the acquisition deadline, which is checked first.
    (3600 * NS, 'captured at or after verification deadline'),
])
def test_stamp_beyond_future_tolerance_is_rejected(node, ahead_ns, reason):
    expected, _, _ = start_verifying(node)
    assert not judge(node, T0 + NS, T0 + NS + ahead_ns, [expected])
    assert reasons(node) == {reason}


@pytest.mark.parametrize('age_ns, accepted', [(MAX_AGE, True), (MAX_AGE + 1, False)])
def test_age_boundary_is_unchanged(node, age_ns, accepted):          # positive control
    expected, _, _ = start_verifying(node)
    assert judge(node, T0 + 2 * NS, T0 + 2 * NS - age_ns, [expected]) is accepted
    assert reasons(node) == (set() if accepted else {'too old'})


@pytest.mark.parametrize('offset_ns, accepted', [(0, True), (-1, False)])
def test_window_start_boundary_is_unchanged(node, offset_ns, accepted):   # positive control
    expected, _, _ = start_verifying(node)
    assert judge(node, T0 + 100_000_000, T0 + offset_ns, [expected]) is accepted
    assert reasons(node) == (set() if accepted else {'captured before verification window'})


# Limit handling (positive controls: v1.1 compared in floating point and handled these; v1.1.1 must
# not overflow or round the configured limit upward).

def test_unlimited_marker_max_age_accepts_old_evidence(node_with):
    n = node_with(marker_max_age=math.inf)
    expected, _, _ = start_verifying(n)
    assert judge(n, T0 + 12 * NS, T0 + 100_000_000, [expected])


@pytest.mark.parametrize('age_ns, accepted', [(1_000_000_000, True), (1_000_000_001, False)])
def test_fractional_marker_max_age_is_not_rounded_up(node_with, age_ns, accepted):
    # 1.0000000006 s = 1000000000.6 ns: an age of 1000000001 ns exceeds it.
    n = node_with(marker_max_age=1.0000000006)
    expected, _, _ = start_verifying(n)
    assert judge(n, T0 + 3 * NS, T0 + 3 * NS - age_ns, [expected]) is accepted
    assert reasons(n) == (set() if accepted else {'too old'})


# ---------------------------------------------------------- F3: deadlines

def test_default_deadline_ordering_verification_before_station(node):
    _, v, s = start_verifying(node)
    assert v < s


@pytest.mark.parametrize('judged_offset, accepted', [(-1, True), (0, False), (1, False)])
def test_judgment_boundary_at_verification_deadline(node, judged_offset, accepted):
    expected, v, _ = start_verifying(node)
    judged = v + judged_offset
    assert judge(node, judged, judged - 50_000_000, [expected]) is accepted
    assert reasons(node) == (set() if accepted else {'judged at or after verification deadline'})


@pytest.mark.parametrize('judged_offset, accepted', [(-1, True), (0, False), (1, False)])
def test_judgment_boundary_at_earlier_station_deadline(node, judged_offset, accepted):
    expected, v, s = start_verifying(node, station_deadline_ns=T0 + 5 * NS)
    assert s < v
    judged = s + judged_offset
    assert judge(node, judged, judged - 50_000_000, [expected]) is accepted
    assert reasons(node) == (set() if accepted else {'judged at or after verification deadline'})


@pytest.mark.parametrize('stamp_offset, accepted', [(-1, True), (0, False)])
def test_acquisition_boundary_at_deadline(node, stamp_offset, accepted):
    # Judged 1 ns before the deadline; an image stamped at the deadline is in the future by 1 ns
    # (inside the tolerance) but was not acquired before the deadline.
    expected, v, _ = start_verifying(node)
    assert judge(node, v - 1, v + stamp_offset, [expected]) is accepted
    assert reasons(node) == (set() if accepted
                             else {'captured at or after verification deadline'})


def test_judged_before_verification_deadline_survives_late_tick(node):    # positive control
    expected, v, s = start_verifying(node)
    assert judge(node, v - 1, v - 50_000_000, [expected])
    assert tick_at(node, v + 50_000_000) == 'verified'


def test_judged_in_time_is_not_committed_at_station_deadline(node):
    expected, v, s = start_verifying(node, station_deadline_ns=T0 + 5 * NS)
    assert judge(node, s - 1, s - 50_000_000, [expected])
    assert tick_at(node, s) != 'verified'


def test_judged_in_time_is_committed_just_before_station_deadline(node):  # positive control
    expected, v, s = start_verifying(node, station_deadline_ns=T0 + 5 * NS)
    assert judge(node, s - 1, s - 50_000_000, [expected])
    assert tick_at(node, s - 1) == 'verified'


def test_judged_after_deadline_then_ticked_is_not_verified(node):
    # Original defect reproduction 3a: captured and judged after the verification deadline,
    # before the next tick.
    expected, v, _ = start_verifying(node)
    judge(node, v + 50_000_000, v + 40_000_000, [expected])
    assert tick_at(node, v + 60_000_000) != 'verified'
    assert reasons(node) == {'judged at or after verification deadline'}
