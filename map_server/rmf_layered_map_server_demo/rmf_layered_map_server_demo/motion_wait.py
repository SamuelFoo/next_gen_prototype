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

"""Delay a demo obstacle report while the map has a chance to clear."""

from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPException
import json
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rmf_prototype_msgs.msg import Plan, PlanError, PlanId
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from ._vision import _classify, _jpeg


_WAIT = 2.0
_INFERENCE_TIMEOUT = 1.8


class _MotionWait(Node):
    """Hold at most one report for the current plan of a single robot."""

    def __init__(self):
        super().__init__('motion_wait')
        self.policy = self.declare_parameter('policy', 'immediate').value
        self.plan_id = self.pending = self.image = self.job = None
        self.pool = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(PlanError, 'plan/error', latched)
        self.status = self.create_publisher(String, 'motion/decision', 10)
        self.create_subscription(PlanError, 'motion/blocked', self._blocked, latched)
        if self.policy == 'immediate':
            return

        self.create_subscription(Plan, 'plan', self._plan, latched)
        self.create_subscription(PlanId, 'plan/cleared', self._cleared, 10)
        if self.policy == 'vision':
            self.port = self.declare_parameter('port', 11437).value
            self.pool = ThreadPoolExecutor(max_workers=1)
            self.frames = self.create_publisher(CompressedImage, 'motion/input/compressed', 5)
            self.activity = self.create_publisher(String, 'motion/activity', 10)
            self.create_subscription(
                Image, 'inner/camera/image', self._camera, qos_profile_sensor_data
            )
        self.create_timer(0.02, self._tick)

    def _plan(self, plan):
        self.plan_id = plan.plan_id
        if self.pending and self.pending.plan_id != self.plan_id:
            self._finish('superseded')

    def _cleared(self, plan_id):
        if self.pending and self.pending.plan_id == plan_id:
            self._finish('clear' if monotonic() < self.deadline else 'replan')

    def _camera(self, image):
        self.image = image
        self.received = monotonic()

    def _blocked(self, error):
        if self.pending == error:
            return
        if self.pending:
            self._finish('replan')
        self.pending = error
        now = monotonic()
        self.deadline = now + _WAIT
        if (self.policy == 'immediate' or error.error.code != PlanError.CODE_PATH_BLOCKED
                or error.plan_id != self.plan_id):
            self._finish('replan')
        elif self.policy == 'fixed':
            self.status.publish(String(data='wait (fixed)'))
        elif self.job or self.image is None or now - self.received > 0.2:
            self._finish('replan')
        else:
            self.started = now
            self._query()

    def _query(self):
        jpeg = _jpeg(self.image)
        if jpeg is None:
            self._finish('replan')
            return
        self.frames.publish(CompressedImage(header=self.image.header, format='jpeg', data=jpeg))
        self.status.publish(String(data='wait (inference)'))
        self.job = self.pool.submit(_classify, jpeg, self.port, _INFERENCE_TIMEOUT)

    def _tick(self):
        now = monotonic()
        if self.pending and now >= self.deadline:
            self._finish('replan')
        if not self.job:
            return
        elapsed = now - self.started
        if not self.job.done():
            if self.pending and elapsed >= _INFERENCE_TIMEOUT:
                self._finish('replan')
            return
        try:
            label = self.job.result()
        except (ValueError, OSError, HTTPException, KeyError, TypeError, IndexError) as error:
            self.get_logger().warning(str(error))
            label = None
        self.job = None
        current = self.pending is not None and elapsed < _INFERENCE_TIMEOUT
        self.activity.publish(String(data=json.dumps({
            'output': label, 'latency': round(elapsed, 3), 'current': current,
        })))
        if current and label in ('passing', 'temporary'):
            self.status.publish(String(data=f'wait ({label})'))
        elif self.pending:
            self._finish('replan')

    def _finish(self, decision):
        if decision == 'replan':
            self.output.publish(self.pending)
        self.status.publish(String(data=decision))
        self.pending = None


def main():
    """Run the demo blockage relay."""
    rclpy.init()
    node = _MotionWait()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.pool:
            node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
