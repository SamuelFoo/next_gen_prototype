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

import cv2
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rmf_prototype_msgs.msg import Plan, PlanError, Progress
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from ._motion import _occupied
from ._vision import _classify


_WAIT = 2.0
_INFERENCE_TIMEOUT = 1.8


class _MotionWait(Node):
    """Hold at most one report for the current plan of a single robot."""

    def __init__(self):
        super().__init__('motion_wait')
        self.policy = self.declare_parameter('policy', 'immediate').value
        self.port = self.declare_parameter('port', 11437).value
        self.plan = self.reached = self.route = None
        self.pending = self.center = self.image = self.job = None
        self.last_map = self.next_query = 0.0
        self.started = 0.0
        self.pool = ThreadPoolExecutor(max_workers=1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(PlanError, 'plan/error', latched)
        self.status = self.create_publisher(String, 'motion/decision', 10)
        self.create_subscription(Plan, 'plan', self._plan, latched)
        self.create_subscription(Progress, 'plan/progress', self._progress, latched)
        self.create_subscription(OccupancyGrid, '/map', self._map, latched)
        self.create_subscription(PlanError, 'motion/blocked', self._blocked, latched)
        if self.policy == 'vision':
            self.frames = self.create_publisher(CompressedImage, 'motion/input/compressed', 5)
            self.activity = self.create_publisher(String, 'motion/activity', 10)
            self.create_subscription(Image, 'inner/camera/image', self._camera,
                                     qos_profile_sensor_data)
        self.create_timer(0.02, self._tick)

    def _plan(self, plan):
        if self.plan is None or plan.plan_id != self.plan.plan_id:
            if self.pending:
                self._finish('superseded')
            self.reached = self.center = self.route = None
            self.next_query = 0.0
        self.plan = plan

    def _progress(self, progress):
        if self.plan and progress.plan_id == self.plan.plan_id:
            self.reached = max(self.reached or 0, progress.reached_waypoint)

    def _camera(self, image):
        self.image = image
        self.received = monotonic()

    def _map(self, grid):
        if (self.reached is None or grid.header.frame_id != 'map'
                or grid.info.resolution <= 0 or not grid.data
                or len(grid.data) != grid.info.width * grid.info.height):
            return
        now = monotonic()
        self.last_map = now
        # Progress can advance during a wait. Check the route that triggered it.
        if not self.pending:
            points = self.plan.waypoints[self.reached:]
            self.route = np.array([wp.position for wp in points])
        hits = _occupied(grid, self.route, 0.49) if len(self.route) > 1 else ()
        if not len(hits):
            self.center = None
            if self.pending:
                self._finish('clear' if now < self.deadline else 'replan')
            return

        center = hits.mean(axis=0)
        if self.center is not None and np.linalg.norm(center - self.center) < 0.8:
            return
        # A response for an earlier obstruction cannot justify a new wait.
        if self.pending:
            self._finish('replan')
            return
        self.center = center
        self.label = None
        if self.policy == 'vision':
            self._query(now)

    def _query(self, now):
        # Start during the executor's debounce period. Never queue stale frames.
        image = self.image
        if (self.job or now < self.next_query or image is None or now - self.received > 0.2
                or not image.width or image.encoding != 'rgb8' or image.step < image.width * 3
                or len(image.data) != image.height * image.step or not image.data):
            self.center = None
            return
        rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
        rgb = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
        jpeg = cv2.imencode('.jpg', rgb[:, :, ::-1])[1].tobytes()
        self.frames.publish(CompressedImage(header=image.header, format='jpeg', data=jpeg))
        self.subject = self.center
        self.started = now
        self.job = self.pool.submit(_classify, jpeg, self.port, _INFERENCE_TIMEOUT)

    def _blocked(self, error):
        if self.pending:
            if self.pending == error:
                return
            self._finish('replan')
        now = monotonic()
        if (self.policy == 'immediate' or error.error.code != PlanError.CODE_PATH_BLOCKED
                or not error.error.message.startswith('Updated map blocks the remaining route')
                or not self.plan or self.plan.plan_id != error.plan_id
                or self.center is None or now - self.last_map > 0.6):
            self.output.publish(error)
            self.status.publish(String(data='replan'))
            return
        self.pending = error
        self.deadline = now + _WAIT
        if self.policy == 'fixed':
            self.status.publish(String(data='wait (fixed)'))
        elif self.policy == 'vision' and now - self.started < _INFERENCE_TIMEOUT:
            if self.job:
                self.status.publish(String(data='wait (inference)'))
            else:
                self._decide()
        else:
            self._finish('replan')

    def _decide(self):
        if self.label in ('passing', 'temporary'):
            self.status.publish(String(data=f'wait ({self.label})'))
        else:
            self._finish('replan')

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
        current = self.subject is self.center and elapsed < _INFERENCE_TIMEOUT
        self.activity.publish(String(data=json.dumps({
            'output': label, 'latency': round(elapsed, 3), 'current': current,
        })))
        if current:
            self.label = label
            if self.pending:
                self._decide()
        elif self.pending:
            self._finish('replan')

    def _finish(self, decision):
        if decision == 'replan':
            self.output.publish(self.pending)
        self.status.publish(String(data=decision))
        self.next_query = self.deadline
        self.center = self.pending = None


def main():
    """Run the demo blockage relay."""
    rclpy.init()
    node = _MotionWait()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
