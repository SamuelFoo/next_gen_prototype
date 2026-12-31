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
import json
from time import monotonic
from unittest.mock import Mock

from rmf_layered_map_server_demo.motion_wait import _MotionWait
from rmf_prototype_msgs.msg import Plan, PlanError


def test_late_reply_cannot_hold_a_replacement_plan():
    relay = _MotionWait.__new__(_MotionWait)
    relay.output = Mock()
    relay.activity = Mock()
    relay.status = Mock()
    relay.pending = PlanError()
    relay.started = monotonic()
    relay.deadline = relay.started + 2.0
    relay.job = Future()
    replacement = Plan()
    replacement.plan_id.plan_version = 1
    # A clearance for another plan cannot resolve the outstanding report.
    relay._cleared(replacement.plan_id)
    relay.status.publish.assert_not_called()
    relay._plan(replacement)

    relay.job.set_result('passing')
    relay._tick()
    relay.output.publish.assert_not_called()
    assert relay.pending is None
    assert relay.status.publish.call_args.args[0].data == 'superseded'
    assert not json.loads(relay.activity.publish.call_args.args[0].data)['current']
