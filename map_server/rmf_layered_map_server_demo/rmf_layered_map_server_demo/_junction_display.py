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

"""Display live junction observations and relay decisions in RViz."""

import json
from functools import lru_cache
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

from geometry_msgs.msg import PoseArray
import rclpy
from PIL import Image as Pillow
from PIL import ImageDraw, ImageFont
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rmf_layered_map_msgs.msg import MapRegionUpdate
from rmf_prototype_msgs.msg import Plan
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from ._junction_markers import _actors, _fixtures, _observation, _route
from ._visitor import _visitor_meshes
from .motion_wait import _INFERENCE_TIMEOUT, _WAIT


@lru_cache
def _font(size, bold):
    try:
        return ImageFont.truetype('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default(size=size)


_POLICIES = {
    'immediate': 'Replan immediately',
    'fixed': f'Wait up to {_WAIT:g} seconds',
    'vision': 'Qwen3-VL 4B',
}
_MISSIONS = {
    'ready': 'Ready',
    'accepted': 'On the way',
    'succeeded': 'Delivery complete',
    'failed': 'Navigation failed',
}


class _Display(Node):
    def __init__(self, meshes):
        super().__init__('aisle_display')
        self.policy = self.declare_parameter('policy', 'immediate').value
        obstacle = self.declare_parameter('obstacle', 'pedestrian').value
        self.meshes = meshes
        if obstacle in ('pedestrian', 'moving_trolley'):
            _visitor_meshes(meshes)
        self.plan = -1
        self.mission = 'ready'
        self.action = self.image = self.reply = None
        self.received = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = qos_profile_sensor_data
        warehouse = self.create_publisher(MarkerArray, '/aisle/warehouse', latched)
        warehouse.publish(_fixtures(obstacle))
        self.actors = self.create_publisher(MarkerArray, '/aisle/actors', 3)
        self.observation = self.create_publisher(MarkerArray, '/aisle/observation', 3)
        self.route = self.create_publisher(MarkerArray, '/aisle/plan', latched)
        self.route.publish(_route())
        self.panel = self.create_publisher(Image, '/aisle/decisions', 3)

        self.create_subscription(PoseArray, '/aisle/scene', self._scene, sensor)
        self.create_subscription(MapRegionUpdate, '/map/region_updates', self._scan, sensor)
        self.create_subscription(Plan, '/robot1/plan', self._path, latched)
        self.create_subscription(String, '/aisle/mission', self._mission, latched)
        if self.policy == 'vision':
            self.create_subscription(
                CompressedImage, '/robot1/motion/input/compressed', self._input, sensor
            )
            self.create_subscription(String, '/robot1/motion/activity', self._reply, 10)
        self.create_subscription(String, '/robot1/motion/decision', self._decision, 10)
        self.create_timer(0.1, lambda: self.panel.publish(self._panel(monotonic())))

    def _scene(self, msg):
        self.actors.publish(_actors(msg.poses, self.meshes))

    def _scan(self, msg):
        self.observation.publish(_observation(msg))

    def _path(self, plan):
        self.plan = plan.plan_id.plan_version
        self.route.publish(_route(plan))

    def _mission(self, msg):
        self.mission = msg.data

    def _input(self, msg):
        self.image = Pillow.open(BytesIO(msg.data)).resize((168, 126))
        self.received = monotonic()
        self.reply = None

    def _reply(self, msg):
        result = json.loads(msg.data)
        if result['current']:
            label = result['output'] or 'no reply'
            self.reply = f'{label}  ·  {round(result["latency"] * 1000)} ms'

    def _decision(self, msg):
        now = monotonic()
        if self.action != 'wait':
            self.original_plan = self.plan
            self.started = now
            if now - self.received > _INFERENCE_TIMEOUT:
                self.image = self.reply = None
        self.action = msg.data.split()[0]
        self.duration = now - self.started

    def _outcome(self, now):
        if self.action == 'wait':
            wait = min(now - self.started, _WAIT)
            return 'Waiting to replan', f'{wait:.1f} of {_WAIT:g} seconds'
        if self.action == 'clear':
            return f'Kept plan {self.original_plan}', f'Path cleared in {self.duration:.1f} s'
        if self.action == 'replan':
            title = 'Requested replan'
            if self.plan > self.original_plan:
                title = f'Switched to plan {self.plan}'
            detail = (
                f'Waited {self.duration:.1f} s' if self.duration >= 0.05 else 'Requested immediately'
            )
            return title, detail
        return 'Plan changed', 'Request cancelled'

    def _panel(self, now):
        panel = Pillow.new('RGB', (544, 252), '#f7f9fa')
        draw = ImageDraw.Draw(panel)

        def text(x, y, label, size=20, color='#17354a', bold=False):
            draw.text((x, y), label, font=_font(size, bold), fill=color, anchor='lt')

        draw.rectangle((0, 0, 543, 67), '#20394b')
        text(20, 20, _POLICIES[self.policy], 26, 'white', bold=True)
        if self.plan >= 0:
            text(395, 24, f'RMF plan {self.plan}', 21, '#adf7bf')

        if self.mission != 'accepted' or not self.action:
            text(20, 140, _MISSIONS[self.mission], 32, bold=True)
        else:
            x = 20
            if self.image:
                panel.paste(self.image, (20, 95))
                x = 208
            if self.policy == 'vision':
                fallback = 'Waiting for model' if self.action == 'wait' else 'No current reply'
                text(x, 100, self.reply or fallback, 22, bold=True)
            action, detail = self._outcome(now)
            text(x, 143, action, 24, '#00694c', bold=True)
            text(x, 185, detail)

        return Image(
            height=panel.height, width=panel.width, encoding='rgb8',
            step=3 * panel.width, data=panel.tobytes(),
        )


def main():
    """Publish junction markers and the decision panel for RViz."""
    rclpy.init()
    with TemporaryDirectory() as directory:
        node = _Display(Path(directory))
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
