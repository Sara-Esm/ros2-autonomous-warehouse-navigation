"""
Boundary tests for marker_evidence_rejection() (v1.1.1) and marker_future_tolerance validation.

The function is pure: integer nanoseconds in, a rejection reason (or None) out.
"""

from fractions import Fraction
import math

import pytest
import rclpy
from rclpy.exceptions import InvalidParameterTypeException
from rclpy.parameter import Parameter
from rclpy.time import Time
from vision_msgs.msg import Detection2D, Detection2DArray

from warehouse_bringup.warehouse_autonomy_node import (
    marker_evidence_rejection, seconds_to_limit_ns, VERIFYING, WarehouseAutonomy)

NS = 1_000_000_000
W = 1000 * NS            # verification window start
D = W + 15 * NS          # effective deadline
BASE = dict(window_start_ns=W, deadline_ns=D, max_age_ns=NS, future_tolerance_ns=200_000_000,
            ids=[3], expected_id=3, stationary=True)


def reason(stamp_ns, judged_ns, **overrides):
    return marker_evidence_rejection(stamp_ns=stamp_ns, judged_ns=judged_ns,
                                     **{**BASE, **overrides})


def test_keyword_only():
    with pytest.raises(TypeError):
        marker_evidence_rejection(W, W, W, D, NS, 0, [3], 3, True)


def test_accepts_fresh_evidence_inside_window():
    assert reason(W + NS, W + NS + 84_000_000) is None


@pytest.mark.parametrize('stamp, expected', [
    (0, 'unstamped'), (-1, 'unstamped'),
    (W - 1, 'captured before verification window'), (W, None)])
def test_window_start(stamp, expected):
    assert reason(stamp, W + 10_000_000) == expected


@pytest.mark.parametrize('judged, expected', [
    (D - 1, None), (D, 'judged at or after verification deadline'),
    (D + 1, 'judged at or after verification deadline')])
def test_judgment_deadline(judged, expected):
    assert reason(D - 100_000_000, judged) == expected


@pytest.mark.parametrize('stamp, expected', [
    (D - 1, None), (D, 'captured at or after verification deadline')])
def test_acquisition_deadline(stamp, expected):
    assert reason(stamp, D - 1) == expected


@pytest.mark.parametrize('age, expected', [
    (NS, None), (NS + 1, 'too old'), (0, None)])
def test_maximum_age(age, expected):
    judged = W + 5 * NS
    assert reason(judged - age, judged) == expected


@pytest.mark.parametrize('ahead, expected', [
    (200_000_000, None), (200_000_001, 'captured in the future'),
    (3600 * NS, 'captured in the future')])
def test_future_tolerance(ahead, expected):
    judged = W + NS
    assert reason(judged + ahead, judged, deadline_ns=judged + 7200 * NS) == expected


@pytest.mark.parametrize('ahead, expected', [
    (200_000_001, 'captured in the future'),
    (10 * NS, 'captured in the future'),           # far beyond tolerance, before the deadline
    (3600 * NS, 'captured at or after verification deadline'),   # deadline is checked first
])
def test_future_stamp_against_the_real_deadline(ahead, expected):
    judged = W + NS
    assert reason(judged + ahead, judged) == expected


def test_zero_future_tolerance_rejects_any_future_stamp():
    judged = W + NS
    assert reason(judged, judged, future_tolerance_ns=0) is None
    assert reason(judged + 1, judged, future_tolerance_ns=0) == 'captured in the future'


@pytest.mark.parametrize('ids, stationary, expected', [
    ([], True, 'no marker'), ([4], True, 'wrong id'), ([4, 3], True, None),
    ([3], False, 'robot not stationary')])
def test_content_and_stationarity(ids, stationary, expected):
    assert reason(W + NS, W + NS, ids=ids, stationary=stationary) == expected


@pytest.mark.parametrize('value', ['0.2', 0, True, [0.2]])
def test_wrongly_typed_future_tolerance_is_refused_by_rclpy(value):
    # Declared as a double: rclpy refuses every other override type, including the integer 0.
    rclpy.init()
    try:
        with pytest.raises(InvalidParameterTypeException):
            WarehouseAutonomy(parameter_overrides=[
                Parameter('use_sim_time', value=True),
                Parameter('marker_future_tolerance', value=value)])
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('value', [-0.001, math.inf, -math.inf, math.nan])
def test_invalid_future_tolerance_is_refused(value):
    rclpy.init()
    try:
        with pytest.raises(ValueError, match='marker_future_tolerance'):
            WarehouseAutonomy(parameter_overrides=[
                Parameter('use_sim_time', value=True),
                Parameter('marker_future_tolerance', value=value)])
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('value', [0.0, 0.2, 1.5])
def test_valid_future_tolerance_is_used(value):
    rclpy.init()
    try:
        n = WarehouseAutonomy(parameter_overrides=[
            Parameter('use_sim_time', value=True),
            Parameter('marker_future_tolerance', value=value)])
        assert n.marker_future_tolerance == value
        n.timer.cancel()
        n.destroy_node()
    finally:
        rclpy.shutdown()


def test_default_future_tolerance_is_0_2_s():
    rclpy.init()
    try:
        n = WarehouseAutonomy(parameter_overrides=[Parameter('use_sim_time', value=True)])
        assert n.marker_future_tolerance == 0.2
        n.timer.cancel()
        n.destroy_node()
    finally:
        rclpy.shutdown()


# ------------------------------------- missing deadline information fails closed

@pytest.mark.parametrize('missing', ['station', 'verification', 'both'])
def test_missing_deadline_rejects_evidence(missing):
    rclpy.init()
    try:
        n = WarehouseAutonomy(parameter_overrides=[Parameter('use_sim_time', value=True)])
        n.timer.cancel()
        clock = {'ns': W}
        n.sim_now = lambda: Time(nanoseconds=clock['ns'])
        n.settled_now = lambda *args, **kwargs: True
        n.current_index = 1
        n.start_settling()
        n.start_verification()
        assert n.state == VERIFYING and n.verification_deadline_ns() is not None
        if missing in ('station', 'both'):
            n.station_deadline = None
        if missing in ('verification', 'both'):
            n.verify_deadline_ns = None
        assert n.verification_deadline_ns() is None
        clock['ns'] = W + NS
        msg = Detection2DArray()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(W + NS - 50_000_000, NS)
        det = Detection2D()
        det.id = str(n.wp['marker_id'])
        msg.detections.append(det)
        n.marker_detections_cb(msg)
        assert not n.marker_confirmed
        assert set(n.marker_rejections) == {'verification deadline unavailable'}
        n.destroy_node()
    finally:
        rclpy.shutdown()


def test_deadlines_are_cleared_when_a_station_ends():
    rclpy.init()
    try:
        n = WarehouseAutonomy(parameter_overrides=[Parameter('use_sim_time', value=True)])
        n.timer.cancel()
        n.sim_now = lambda: Time(nanoseconds=W)
        n.current_index = 1
        n.start_settling()
        n.start_verification()
        n.on_verified()
        assert (n.verify_deadline_ns, n.station_deadline) == (None, None)
        n.start_settling()
        n.start_verification()
        n.task_failed('test')
        assert (n.verify_deadline_ns, n.station_deadline) == (None, None)
        n.destroy_node()
    finally:
        rclpy.shutdown()


# --------------------------------------- exact limits (no overflow, never rounded upward)

@pytest.mark.parametrize('seconds, expected', [
    (math.inf, None),
    (1.0, 1_000_000_000), (0.2, 200_000_000), (0.0, 0),
    (1.0000000006, 1_000_000_000),      # 1000000000.6 ns: floor, not round
    (0.2000000006, 200_000_000),
    (1e300, math.floor(Fraction(1e300) * NS)),
])
def test_seconds_to_limit_ns(seconds, expected):
    assert seconds_to_limit_ns(seconds) == expected


@pytest.mark.parametrize('seconds', [math.nan, -math.inf])
def test_seconds_to_limit_ns_refuses_nan_and_negative_infinity(seconds):
    with pytest.raises(ValueError):
        seconds_to_limit_ns(seconds)


def test_no_age_limit_when_max_age_is_none():
    assert reason(W, W + 14 * NS, max_age_ns=None) is None


def _node(**params):
    n = WarehouseAutonomy(parameter_overrides=[Parameter('use_sim_time', value=True)] +
                          [Parameter(k, value=v) for k, v in params.items()])
    n.timer.cancel()
    clock = {'ns': W}
    n.sim_now = lambda: Time(nanoseconds=clock['ns'])
    n.settled_now = lambda *args, **kwargs: True
    n.current_index = 1
    n.start_settling()
    n.start_verification()
    return n, clock


def _judge(n, clock, judged_ns, stamp_ns):
    clock['ns'] = judged_ns
    msg = Detection2DArray()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, NS)
    det = Detection2D()
    det.id = str(n.wp['marker_id'])
    msg.detections.append(det)
    n.marker_detections_cb(msg)
    return n.marker_confirmed, set(n.marker_rejections)


def test_huge_finite_future_tolerance_is_handled():
    rclpy.init()
    try:
        n, clock = _node(marker_future_tolerance=1e300)
        assert _judge(n, clock, W + NS, W + 6 * NS) == (True, set())   # 5 s ahead, before deadline
        n.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('ahead_ns, expected', [
    (200_000_000, (True, set())), (200_000_001, (False, {'captured in the future'}))])
def test_fractional_future_tolerance_is_not_rounded_up(ahead_ns, expected):
    rclpy.init()
    try:
        n, clock = _node(marker_future_tolerance=0.2000000006)
        assert _judge(n, clock, W + NS, W + NS + ahead_ns) == expected
        n.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('value', [math.nan, -math.inf])
def test_meaningless_marker_max_age_is_refused(value):
    rclpy.init()
    try:
        with pytest.raises(ValueError, match='marker_max_age'):
            WarehouseAutonomy(parameter_overrides=[
                Parameter('use_sim_time', value=True), Parameter('marker_max_age', value=value)])
    finally:
        rclpy.shutdown()
