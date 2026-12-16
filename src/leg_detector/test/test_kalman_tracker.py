# Copyright 2026 TFG-Turtlebot3 contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for Kalman-based object tracking."""

import numpy as np
import pytest
import rclpy
from leg_detector.joint_leg_tracker import KalmanMultiTrackerNode, ObjectTracked
from leg_detector_msgs.msg import Leg, LegArray


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_kalman_track_advances_with_position_observations() -> None:
    track = ObjectTracked(
        0.0,
        0.0,
        now=0,
        confidence=0.9,
        is_person=True,
        in_free_space=0.0,
        scan_frequency=5.0,
    )

    track.update(np.asarray([1.0, 0.0]))
    first_position = track.pos_x
    track.update(np.asarray([2.0, 0.0]))

    assert 0.0 < first_position < track.pos_x < 2.0
    assert track.vel_x > 0.0


def test_kalman_track_predicts_through_a_missed_observation() -> None:
    track = ObjectTracked(
        0.0,
        0.0,
        now=0,
        confidence=0.9,
        is_person=True,
        in_free_space=0.0,
        scan_frequency=5.0,
    )
    track.update(np.asarray([1.0, 0.0]))
    track.update(np.asarray([2.0, 0.0]))
    last_observed_position = track.pos_x

    track.update(np.ma.masked_array([0.0, 0.0], mask=[True, True]))

    assert track.pos_x > last_observed_position


def _tracker_node(leg_pair_min_travel: float = 0.0) -> KalmanMultiTrackerNode:
    node = KalmanMultiTrackerNode()
    node.leg_pair_min_travel = leg_pair_min_travel
    node.how_much_in_free_space = lambda _x, _y: 0.0
    node.publish_tracked_objects = lambda _now: None
    node.publish_tracked_people = lambda _now: None
    return node


def _cluster_message(node, positions, confidence=0.9) -> LegArray:
    message = LegArray()
    message.header.frame_id = "map"
    message.header.stamp = node.get_clock().now().to_msg()
    for x, y in positions:
        leg = Leg()
        leg.position.x = x
        leg.position.y = y
        leg.confidence = confidence
        message.legs.append(leg)
    return message


def test_tracker_keeps_leg_tracks_through_missed_scans() -> None:
    node = _tracker_node()
    try:
        node.detected_clusters_callback(_cluster_message(node, [(1.0, 0.0)]))
        for _ in range(5):
            node.detected_clusters_callback(_cluster_message(node, []))

        assert len(node.objects_tracked) == 1
        assert not node.objects_tracked[0].is_person
    finally:
        node.destroy_node()


def test_stationary_leg_pair_becomes_person_after_repeated_observations() -> None:
    node = _tracker_node()
    try:
        pair = [(1.0, -0.15), (1.0, 0.15)]
        for _ in range(node.leg_pair_min_observations - 1):
            node.detected_clusters_callback(_cluster_message(node, pair))
            assert all(not track.is_person for track in node.objects_tracked)

        node.detected_clusters_callback(_cluster_message(node, pair))

        people = [track for track in node.objects_tracked if track.is_person]
        assert len(people) == 1

        for _ in range(5):
            node.detected_clusters_callback(_cluster_message(node, []))

        people = [track for track in node.objects_tracked if track.is_person]
        assert len(people) == 1
        assert not people[0].seen_in_current_scan
    finally:
        node.destroy_node()


def test_leg_pair_requires_both_tracks_to_move_when_configured() -> None:
    node = _tracker_node(leg_pair_min_travel=0.15)
    try:
        pair = [(1.0, -0.15), (1.0, 0.15)]
        for _ in range(node.leg_pair_min_observations + 2):
            node.detected_clusters_callback(_cluster_message(node, pair))

        assert not any(track.is_person for track in node.objects_tracked)

        for step in range(1, 12):
            x = 1.0 + step * 0.1
            node.detected_clusters_callback(
                _cluster_message(node, [(x, -0.15), (x, 0.15)])
            )

        assert sum(track.is_person for track in node.objects_tracked) == 1
    finally:
        node.destroy_node()


def test_person_keeps_id_while_moving() -> None:
    node = _tracker_node()
    try:
        for _ in range(node.leg_pair_min_observations):
            node.detected_clusters_callback(
                _cluster_message(node, [(1.0, -0.15), (1.0, 0.15)])
            )

        person = next(track for track in node.objects_tracked if track.is_person)
        original_id = person.id_num

        for step in range(1, 8):
            x = 1.0 + step * 0.1
            node.detected_clusters_callback(
                _cluster_message(node, [(x, -0.15), (x, 0.15)])
            )
            people = [track for track in node.objects_tracked if track.is_person]
            assert len(people) == 1
            assert people[0].id_num == original_id

        assert person.pos_x > 1.0
    finally:
        node.destroy_node()


def test_low_confidence_clusters_do_not_form_a_person() -> None:
    node = _tracker_node()
    try:
        pair = [(1.0, -0.15), (1.0, 0.15)]
        for _ in range(node.leg_pair_min_observations + 2):
            node.detected_clusters_callback(
                _cluster_message(node, pair, confidence=0.6)
            )

        assert not any(track.is_person for track in node.objects_tracked)
    finally:
        node.destroy_node()


def test_pair_observation_count_resets_after_a_missed_scan() -> None:
    node = _tracker_node()
    try:
        pair = [(1.0, -0.15), (1.0, 0.15)]
        for _ in range(node.leg_pair_min_observations - 1):
            node.detected_clusters_callback(_cluster_message(node, pair))

        node.detected_clusters_callback(_cluster_message(node, []))
        node.detected_clusters_callback(_cluster_message(node, pair))

        assert not any(track.is_person for track in node.objects_tracked)

        for _ in range(node.leg_pair_min_observations - 1):
            node.detected_clusters_callback(_cluster_message(node, pair))

        assert sum(track.is_person for track in node.objects_tracked) == 1
    finally:
        node.destroy_node()
