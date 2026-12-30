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

"""Try a bounded wait before requesting a new plan in the simulation demo."""

from functools import partial
from time import monotonic

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rmf_prototype_msgs.msg import Plan, PlanError, Progress
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from ._motion import TTL
from .motion_replay import _Replay


class _MotionWait(Node):
    """Relay executor errors, holding only a matching map blockage."""

    def __init__(self):
        super().__init__('motion_wait')
        self.fixed = self.declare_parameter('fixed_wait', False).value
        masks = self.declare_parameter('use_masks', False).value
        self.state = _Replay(0.49, 2.0, masks)
        self.pending = None
        self.last_map = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static_tf = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(PlanError, 'plan/error', latched)
        self.status = self.create_publisher(String, 'motion/decision', 10)
        self.tracks = self.create_publisher(MarkerArray, 'motion/tracks', 5)
        self.projection = self.create_publisher(Image, 'motion/projection', 5)
        for topic, kind, qos in (
            ('plan', Plan, latched),
            ('plan/progress', Progress, latched),
            ('/map', OccupancyGrid, latched),
            ('inner/tf_static', TFMessage, static_tf),
            ('inner/tf', TFMessage, qos_profile_sensor_data),
            ('inner/camera/info', CameraInfo, qos_profile_sensor_data),
            ('inner/camera/image', Image, qos_profile_sensor_data),
            ('inner/scan', LaserScan, qos_profile_sensor_data),
            ('inner/motion_hint', String, 5),
        ):
            self.create_subscription(kind, topic, partial(self._receive, topic), qos)
        if masks:
            topic = 'inner/camera/masks'
            self.create_subscription(Image, topic, partial(self._receive, topic),
                                     qos_profile_sensor_data)
        self.create_subscription(PlanError, 'motion/blocked', self._blocked, latched)
        self.create_timer(0.05, self._timeout)

    def _receive(self, topic, msg):
        now = monotonic()
        if topic == 'plan' and self.pending and msg.plan_id != self.pending.plan_id:
            self._finish('superseded')
        try:
            for tracks, projection in self.state.receive(topic, msg, now):
                self.tracks.publish(tracks)
                self.projection.publish(projection)
        except (ValueError, KeyError, TypeError) as error:
            self.state.hints.clear()
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
        if topic == '/map' and self.state.grid is msg:
            self.last_map = now
            if self.pending and self.state.reports[-1]['clearance'] is not None:
                elapsed = self.state.reports[-1]['clearance']
                self._finish('clear' if elapsed <= self.state.wait else 'replan')

    def _blocked(self, error):
        now = monotonic()
        if self.pending:
            if self.pending == error:
                return
            self._finish('replan')
        self.pending = error
        if self.last_map is not None and now - self.last_map <= TTL:
            self._receive('plan/error', error)
        if not self.state.reports:
            self._finish('replan')
            return
        reason = self._wait_reason(self.state.reports[-1])
        if reason:
            self.status.publish(String(data=f'wait ({reason})'))
        else:
            self._finish('replan')

    def _wait_reason(self, report):
        if self.fixed:
            return 'fixed'
        delays = report['delays']
        if delays['assisted']:
            return 'tracker' if delays['tracker'] else 'vision'
        return None

    def _timeout(self):
        if self.pending and monotonic() - self.state.reports[-1]['time'] >= self.state.wait:
            self._finish('replan')

    def _finish(self, decision):
        if decision == 'replan':
            self.output.publish(self.pending)
        self.status.publish(String(data=decision))
        self.pending = None
        self.state.reports.clear()


def main():
    """Run the simulation-only error relay."""
    rclpy.init()
    node = _MotionWait()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
