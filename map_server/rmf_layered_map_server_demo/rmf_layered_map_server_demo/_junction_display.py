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
from ._vision import _camera_image
from ._visitor import _visitor_meshes
from .motion_wait import _INFERENCE_TIMEOUT, _WAIT


@lru_cache
def _font(size, bold):
    try:
        return ImageFont.truetype('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default(size=size)


_POLICIES = {
    'immediate': ('Immediate replanning', 'Request a new plan as soon as the route is blocked.'),
    'fixed': ('Fixed wait', f'Wait up to {_WAIT:g} seconds for the route to clear.'),
    'vision': ('Qwen3-VL 4B', 'Wait for passing or temporary. Otherwise replan.'),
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
        self.camera = self.event = None
        self.frame = {}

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
        else:
            self.create_subscription(Image, '/robot1/inner/camera/image', self._camera, sensor)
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

    def _camera(self, msg):
        self.camera = msg

    def _input(self, msg):
        self.frame = {
            'image': Pillow.open(BytesIO(msg.data)).resize((168, 126)),
            'time': monotonic(),
        }

    def _reply(self, msg):
        result = json.loads(msg.data)
        if result['current']:
            self.frame['label'] = result['output'] or 'no reply'
            self.frame['ms'] = round(result['latency'] * 1000)

    def _decision(self, msg):
        now = monotonic()
        if not self.event or self.event['action'] != 'wait':
            if self.camera:
                image = _camera_image(self.camera)
                self.frame = {'image': image.resize((168, 126)) if image else None}
            elif now - self.frame.get('time', now) > _INFERENCE_TIMEOUT:
                self.frame = {}
            # The reply and decision can arrive in either order on separate topics.
            self.event = {'plan': self.plan, 'started': now, 'frame': self.frame}
        self.event['action'] = msg.data.split()[0]
        self.event['duration'] = now - self.event['started']

    def _outcome(self, now):
        event = self.event
        action = event['action']
        elapsed = event['duration']
        if action == 'wait':
            wait = min(now - event['started'], _WAIT)
            return 'Waiting to replan', f'{wait:.1f} of {_WAIT:g} seconds'
        if action == 'clear':
            return f'Kept plan {event["plan"]}', f'Path cleared in {elapsed:.1f} s'
        if action == 'replan':
            title = 'Requested replan'
            if self.plan > event['plan']:
                title = f'Switched to plan {self.plan}'
            return title, f'Waited {elapsed:.1f} s' if elapsed >= 0.05 else 'Requested immediately'
        return 'Plan changed', 'Request cancelled'

    def _panel(self, now):
        panel = Pillow.new('RGB', (544, 370), '#f7f9fa')
        draw = ImageDraw.Draw(panel)

        def text(x, y, label, size=20, color='#17354a', bold=False):
            draw.text((x, y), label, font=_font(size, bold), fill=color, anchor='lt')

        title, description = _POLICIES[self.policy]
        draw.rectangle((0, 0, 543, 67), '#20394b')
        text(20, 20, title, 26, 'white', bold=True)
        if self.plan >= 0:
            text(395, 24, f'RMF plan {self.plan}', 21, '#adf7bf')
        text(20, 90, description, 19)

        if self.mission == 'accepted' and self.event:
            frame = self.event['frame']
            if frame.get('image'):
                panel.paste(frame['image'], (20, 148))
            if self.policy == 'vision':
                if 'label' in frame:
                    text(208, 148, f'Qwen replied in {frame["ms"]} ms')
                    text(208, 177, frame['label'], 24, bold=True)
                else:
                    waiting = self.event['action'] == 'wait'
                    text(208, 163, 'Waiting for model' if waiting else 'No current reply')
            else:
                text(208, 163, 'Camera at report')
            action, detail = self._outcome(now)
            text(208, 215, action, 24, '#00694c', bold=True)
            text(208, 251, detail)
        else:
            text(20, 190, _MISSIONS[self.mission], 32, bold=True)

        draw.line((20, 306, 524, 306), '#c7d3d9')
        text(20, 330, 'RMF path', 19, '#008640', bold=True)
        text(207, 330, 'Robot', 19, '#157ccb', bold=True)
        text(371, 330, 'Lidar returns', 19, '#bf480f', bold=True)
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
