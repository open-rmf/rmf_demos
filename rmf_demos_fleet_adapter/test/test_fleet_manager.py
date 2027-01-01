# Copyright 2027 Moksh Rohilla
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

"""Tests for the demo fleet manager."""

import math

import pytest
from rmf_demos_fleet_adapter.fleet_manager import angular_distance


@pytest.mark.parametrize(
    'start,goal,expected',
    [
        (90, -90, 180),
        (-30, 60, 90),
        (179, -179, 2),
        (-179, 179, 2),
        (180, -180, 0),
        (0, 0, 0),
        (10, 40, 30),
        (0, 270, 90),
    ],
)
def test_angular_distance(start, goal, expected):
    """Check the turn used in navigation and arrival estimates."""
    distance = angular_distance(math.radians(start), math.radians(goal))
    assert distance == pytest.approx(math.radians(expected))
