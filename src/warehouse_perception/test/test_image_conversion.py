"""A frame the bridge cannot convert to bgr8 is skipped; the next valid frame is processed."""

import cv2
import numpy as np
import pytest
import rclpy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from warehouse_perception.aruco_station_detector import ArucoStationDetector


class Recorder:
    """Stands in for a publisher and keeps every published message."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture
def detector():
    rclpy.init()
    node = ArucoStationDetector()
    recorders = {
        'marker_id': Recorder(),
        'marker_detected': Recorder(),
        'marker_detections': Recorder(),
    }
    node.marker_pub = recorders['marker_id']
    node.detected_pub = recorders['marker_detected']
    node.detections_pub = recorders['marker_detections']
    try:
        yield node, recorders
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def float_image(sec, nanosec):
    """Return a 4x4 32FC1 image, as in the earlier reproduction (not convertible to bgr8)."""
    msg = Image()
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
    msg.header.frame_id = 'camera_link'
    msg.height, msg.width, msg.encoding, msg.is_bigendian = 4, 4, '32FC1', 0
    msg.step = 4 * 4
    msg.data = bytes(4 * 4 * 4)
    return msg


def marker_image(marker_id, sec, nanosec):
    """Return an rgb8 image showing one DICT_5X5_50 marker on a white border."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        gray = cv2.aruco.generateImageMarker(dictionary, marker_id, 200)
    else:
        gray = cv2.aruco.drawMarker(dictionary, marker_id, 200)
    gray = cv2.copyMakeBorder(gray, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
    msg = CvBridge().cv2_to_imgmsg(np.dstack([gray, gray, gray]), encoding='rgb8')
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
    msg.header.frame_id = 'camera_link'
    return msg


def test_unconvertible_frame_is_skipped_and_next_frame_is_processed(detector):
    node, recorders = detector

    node.image_callback(float_image(100, 1))  # must not raise
    for name, recorder in recorders.items():
        assert recorder.messages == [], f'published on {name} for an unconverted frame'

    node.image_callback(marker_image(2, 101, 500))
    detections = recorders['marker_detections'].messages
    assert len(detections) == 1
    assert detections[0].header.stamp.sec == 101
    assert detections[0].header.stamp.nanosec == 500
    assert [d.results[0].hypothesis.class_id for d in detections[0].detections] == ['2']
    assert [m.data for m in recorders['marker_id'].messages] == [2]
    assert [m.data for m in recorders['marker_detected'].messages] == [True]
