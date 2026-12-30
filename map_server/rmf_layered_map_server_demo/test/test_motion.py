# Copyright 2026 Open Source Robotics Foundation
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

from concurrent.futures import Future
from time import monotonic
from unittest.mock import Mock

from nav_msgs.msg import OccupancyGrid
import numpy as np
from rmf_layered_map_server_demo._motion import _occupied
from rmf_layered_map_server_demo.motion_wait import _MotionWait
from rmf_prototype_msgs.msg import Plan, PlanError


def test_cell_distance_and_rotated_origin():
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 1.
    grid.data = [51]
    grid.info.origin.position.x = 2.
    grid.info.origin.orientation.w = grid.info.origin.orientation.z = 0.5**0.5
    route = np.array([[0., 1.5], [3., 1.5]])
    assert not len(_occupied(grid, route, 0.49))
    assert np.allclose(_occupied(grid, route, 0.51), [[1.5, 0.5]])
    assert len(_occupied(grid, route - [0., 1.], 0.))
    grid.data = [50]
    assert not len(_occupied(grid, route, 2.))


def test_late_reply_cannot_hold_a_replacement_plan():
    relay = _MotionWait.__new__(_MotionWait)
    relay.output = Mock()
    relay.activity = Mock()
    relay.status = Mock()
    relay.plan = Plan()
    relay.pending = PlanError(plan_id=relay.plan.plan_id)
    relay.center = relay.subject = np.array([1.0, 0.0])
    relay.started = monotonic()
    relay.deadline = relay.started + 2.0
    relay.label = None
    relay.job = Future()
    replacement = Plan()
    replacement.plan_id.plan_version = 1
    relay._plan(replacement)

    # The same cell can also be blocked on the new route.
    relay.center = relay.subject.copy()
    relay.job.set_result('passing')
    relay._tick()
    relay.output.publish.assert_not_called()
    assert relay.pending is None
    assert relay.status.publish.call_args.args[0].data == 'superseded'
    assert relay.label is None
