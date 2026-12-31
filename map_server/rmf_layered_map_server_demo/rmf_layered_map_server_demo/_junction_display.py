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
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from ._junction_markers import _actors, _fixtures, _observation, _route
from ._vision import _camera_image
from ._visitor import _visitor_meshes
from .motion_wait import _INFERENCE_TIMEOUT, _WAIT
from .replan_scenarios import JUNCTION_SCENARIO


@lru_cache
def _font(weight, size):
    path = Path('/usr/share/fonts/truetype/ubuntu') / f'Ubuntu-{weight}.ttf'
    if not path.exists():
        path = 'DejaVuSans-Bold.ttf' if weight == 'B' else 'DejaVuSans.ttf'
    try:
        font = ImageFont.truetype(str(path), size)
    except OSError:
        return ImageFont.load_default(size=size)
    if font.getname()[0] == 'Ubuntu' and font.getname()[1] == 'Regular' and weight != 'R':
        try:
            font.set_variation_by_axes([100, 650 if weight == 'B' else 500])
        except OSError:
            pass
    return font


_POLICIES = {
    'immediate': (
        'Immediate replanning',
        'When the route is blocked, ask RMF for',
        'a new plan immediately.',
    ),
    'fixed': (
        'Fixed wait',
        'Give every blockage up to 2 seconds to',
        'clear before asking RMF for a new plan.',
    ),
    'vision': (
        'Qwen3-VL 4B',
        'Wait for passing or temporary.',
        'Replan for stationary or uncertain.',
    ),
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
        self.progress = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = qos_profile_sensor_data
        warehouse = self.create_publisher(MarkerArray, '/aisle/warehouse', latched)
        warehouse.publish(_fixtures(obstacle))
        self.actors = self.create_publisher(MarkerArray, '/aisle/actors', 3)
        self.observation = self.create_publisher(MarkerArray, '/aisle/observation', 3)
        self.route = self.create_publisher(MarkerArray, '/aisle/plan', latched)
        self.panel = self.create_publisher(Image, '/aisle/decisions', 3)

        self.create_subscription(PoseArray, '/aisle/scene', self._scene, sensor)
        self.create_subscription(MapRegionUpdate, '/map/region_updates', self._scan, sensor)
        self.create_subscription(MarkerArray, '/robot1/path_markers', self._path, latched)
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
        robot = JUNCTION_SCENARIO.robots[0]
        start = robot.pose[0]
        self.progress = (msg.poses[0].position.x - start) / (robot.goal[0] - start)
        self.actors.publish(_actors(msg.poses, self.meshes))

    def _scan(self, msg):
        self.observation.publish(_observation(msg))

    def _path(self, msg):
        for marker in msg.markers:
            if marker.type == Marker.LINE_STRIP and marker.points:
                self.plan += 1
                self.route.publish(_route(marker))
                break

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

    def _panel(self, now):
        panel = Pillow.new('RGB', (544, 450), '#f7f9fa')
        draw = ImageDraw.Draw(panel)
        ink, muted = '#17354a', '#456071'
        teal, amber, rust = '#00694c', '#875200', '#a2380c'

        def text(x, y, label, size=20, weight='R', color=ink, anchor='lt'):
            draw.text((x, y), label, font=_font(weight, size), fill=color, anchor=anchor)

        title, first, second = _POLICIES[self.policy]
        draw.rectangle((0, 0, 543, 67), '#20394b')
        text(21, 20, title, 28, 'B', '#ffffff')
        if self.plan >= 0:
            text(522, 24, f'RMF plan {self.plan}', 21, 'M', '#adf7bf', 'rt')
        text(21, 86, first, 22)
        text(21, 115, second, 22)

        # Horizontal position in this aisle, independent of the changing RMF path.
        text(21, 163, 'Pickup', 18, 'M', muted)
        text(522, 163, 'Dispatch', 18, 'M', muted, 'rt')
        x = round(31 + 481 * min(1, max(0, self.progress)))
        draw.line((31, 199, 512, 199), '#c9d6dc', 5)
        draw.line((31, 199, x, 199), '#2172aa', 5)
        draw.ellipse((x - 8, 191, x + 8, 207), '#157ccb')

        event = self.event
        if self.mission != 'accepted' or not event:
            status = {
                'ready': 'Ready at pickup',
                'accepted': 'Heading to Dispatch',
                'succeeded': 'Delivery complete',
                'failed': 'Navigation failed',
            }[self.mission]
            text(21, 259, status, 32, 'B', teal if self.mission == 'succeeded' else ink)
            if self.mission == 'succeeded':
                text(21, 312, 'The robot reached Dispatch.', 22, 'R', muted)
            elif self.mission != 'failed':
                text(21, 312, 'Watch the green route at the crossing.', 22, 'R', muted)
        else:
            frame = event['frame']
            if frame.get('image'):
                panel.paste(frame['image'], (21, 239))
            if self.policy == 'vision':
                if 'label' in frame:
                    text(207, 239, f'Model reply in {frame["ms"]} ms', 19, 'M', muted)
                    text(207, 267, frame['label'], 24, 'B')
                elif event['action'] == 'wait':
                    text(207, 258, 'Waiting for model', 21, 'M', muted)
                else:
                    text(207, 258, 'No current reply', 21, 'M', muted)
            else:
                text(207, 254, 'Camera at report', 20, 'M', muted)

            action = event['action']
            duration = event['duration']
            if action == 'wait':
                elapsed = min(now - event['started'], _WAIT)
                title, color = 'Holding replan request', amber
                detail = f'{elapsed:.1f} of {_WAIT:.1f} seconds'
            elif action == 'clear':
                title, color = f'Kept plan {event["plan"]}', teal
                detail = f'Path cleared in {duration:.1f} s'
            elif action == 'replan':
                title, color = 'Requested replan', rust
                if self.plan > event['plan']:
                    title = f'Switched to plan {self.plan}'
                detail = (
                    f'Requested after {duration:.1f} s' if duration else 'Requested immediately'
                )
            else:
                title, color, detail = 'Plan changed', muted, 'Request cancelled'
            text(207, 305, title, 27, 'B', color)
            text(207, 343, detail, 21, 'R', muted)

        draw.line((21, 392, 522, 392), '#c7d3d9', 1)
        draw.line((21, 421, 54, 421), '#06bc35', 6)
        text(65, 412, 'RMF path', 18, 'M')
        draw.ellipse((205, 413, 221, 429), '#157ccb')
        text(232, 412, 'Robot', 18, 'M')
        draw.ellipse((353, 413, 369, 429), '#ee5714')
        text(380, 412, 'Lidar returns', 18, 'M')
        return Image(
            height=panel.height,
            width=panel.width,
            encoding='rgb8',
            step=3 * panel.width,
            data=panel.tobytes(),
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
