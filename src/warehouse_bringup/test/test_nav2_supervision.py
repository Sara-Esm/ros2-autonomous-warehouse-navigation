"""Unit tests for the passive supervision helpers (no ROS graph needed)."""

import pytest

from action_msgs.msg import GoalInfo, GoalStatus
from unique_identifier_msgs.msg import UUID

from warehouse_bringup.nav2_supervision import ActionActivityTracker, MotionTracker

S = 1_000_000_000
A, B, C = 1, 2, 3            # goal ids


def goal(goal_id, code):
    """One GoalStatus for the goal with the given small integer id."""
    return GoalStatus(goal_info=GoalInfo(goal_id=UUID(uuid=[goal_id] + [0] * 15)), status=code)


EXECUTING, CANCELING = GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING
SUCCEEDED, CANCELED, ABORTED = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                                GoalStatus.STATUS_ABORTED)


def test_activity_tracker_reports_only_active_goals():
    t = ActionActivityTracker()
    assert t.idle()
    t.update('follow_path', [goal(A, EXECUTING), goal(B, SUCCEEDED)])
    t.update('spin', [goal(C, ABORTED)])
    assert t.active_actions() == {'follow_path': 1}
    t.update('follow_path', [goal(A, CANCELING), goal(B, SUCCEEDED)])
    assert not t.idle()
    t.update('follow_path', [goal(A, CANCELED), goal(B, SUCCEEDED)])
    assert t.idle()


# --- v1.1.1: a goal is cleared only by a terminal status for the same goal id ---------------

def test_empty_array_does_not_erase_an_executing_goal():
    # A temporary duplicate (or restarted) publisher on the same status topic sends an empty
    # array; the original server's executing goal must stay active.
    t = ActionActivityTracker()
    t.update('follow_path', [goal(A, EXECUTING)])
    t.update('follow_path', [])
    assert t.active_actions() == {'follow_path': 1}


def test_array_omitting_the_goal_does_not_erase_it():
    t = ActionActivityTracker()
    t.update('spin', [goal(A, EXECUTING)])
    t.update('spin', [goal(B, SUCCEEDED)])          # another goal's terminal status
    assert t.active_actions() == {'spin': 1}


@pytest.mark.parametrize('code', [SUCCEEDED, CANCELED, ABORTED])
def test_matching_terminal_status_clears_the_goal(code):
    t = ActionActivityTracker()
    t.update('follow_path', [goal(A, EXECUTING)])
    t.update('follow_path', [])
    t.update('follow_path', [goal(A, code)])
    assert t.idle()


def test_active_report_after_terminal_is_ignored():
    t = ActionActivityTracker()
    t.update('follow_path', [goal(A, EXECUTING)])
    t.update('follow_path', [goal(A, SUCCEEDED)])
    t.update('follow_path', [goal(A, EXECUTING)])   # stale array delivered late
    assert t.idle()


def test_goals_are_tracked_per_action():
    t = ActionActivityTracker()
    t.update('spin', [goal(A, EXECUTING)])
    t.update('backup', [goal(A, SUCCEEDED)])        # same id, different action
    assert t.active_actions() == {'spin': 1}


def test_motion_tracker_requires_continuous_stillness():
    m = MotionTracker(linear_tol=0.01, angular_tol=0.02)
    assert not m.fresh(0, 1.0)
    m.update(0.0, 0.0, 0.0, sim_ns=10 * S, wall_ns=100 * S)
    assert m.fresh(100 * S, 1.0)
    assert not m.stationary_for_sim(10 * S + S // 2, 1.0)
    assert not m.stationary_for_sim(11 * S, 1.0)
    m.update(0.0, 0.0, 0.0, sim_ns=11 * S, wall_ns=101 * S)
    assert m.stationary_for_sim(11 * S, 1.0)
    m.update(0.0, 0.0, 0.05, sim_ns=11 * S, wall_ns=101 * S)  # rotating
    assert not m.stationary_for_sim(12 * S, 1.0)
    m.update(0.005, 0.0, 0.0, sim_ns=12 * S, wall_ns=102 * S)  # below tolerance
    m.update(0.0, 0.0, 0.0, sim_ns=13 * S, wall_ns=103 * S)
    assert m.stationary_for_wall(103 * S, 1.0)
    assert not m.fresh(105 * S, 1.0)


def test_missing_or_invalid_samples_break_the_hold():
    m = MotionTracker()
    m.update(0, 0, 0, S, S)
    m.update(0, 0, 0, 10 * S, 10 * S)
    assert not m.stationary_for_sim(10 * S, 1)
    m.update(float('nan'), 0, 0, 11 * S, 11 * S)
    assert not m.stationary_for_wall(11 * S, 1)
