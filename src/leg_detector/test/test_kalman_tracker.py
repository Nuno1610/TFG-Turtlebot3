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

from leg_detector.joint_leg_tracker import ObjectTracked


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
