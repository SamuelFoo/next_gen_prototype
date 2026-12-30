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

"""Optional local visual estimate for the single target in the demo."""

import base64
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from urllib.request import Request, urlopen

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _clearing(boxes):
    """Require the near edge to move away from the center in both intervals."""
    if not isinstance(boxes, list) or len(boxes) != 3:
        raise ValueError('Expected one box per frame')
    gaps = []
    for i, box in enumerate(boxes):
        if not isinstance(box, list) or len(box) != 4 or not all(type(x) is int for x in box):
            raise ValueError('Expected four integer box coordinates')
        left, top, right, bottom = box
        # Coordinates span the entire strip. Convert x to the individual frame.
        left = 3 * left - 1000 * i
        right = 3 * right - 1000 * i
        if not (0 <= left < right <= 1000 and 0 <= top < bottom <= 1000):
            raise ValueError('Box outside its frame')
        # A clipped panel can look narrower as it passes the image boundary.
        if left < 20 or right > 980:
            return False
        gaps.append(max(left - 500, 500 - right))

    # Leave the central 10% clear and allow for small localization errors.
    return gaps[-1] > 50 and all(b - a >= 15 for a, b in zip(gaps, gaps[1:]))


def _locate(frames, model, timeout, llama_port=0, target='red objects'):
    """Locate the target in three consecutive views with one local request."""
    strip = cv2.hconcat([
        cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA) for frame in frames
    ])
    image = base64.b64encode(cv2.imencode('.jpg', strip)[1]).decode()
    prompt = (
        f'Detect {target}. Return exactly three bounding boxes, sorted from left to right. '
        'Use normalized [xmin,ymin,xmax,ymax] coordinates in [0,1000]. '
        'Return compact JSON without spaces.'
    )
    content = [
        {'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,' + image}},
        {'type': 'text', 'text': prompt},
    ]
    body = {
        'model': model,
        'temperature': 0,
        'max_tokens': 80,
        'messages': [{'role': 'user', 'content': content}],
    }
    if llama_port:
        # Keep the local llama.cpp decoder from spending tokens on whitespace.
        body['grammar'] = (
            'root ::= "[" box "," box "," box "]"\n'
            'box ::= "[" num "," num "," num "," num "]"\n'
            'num ::= [0-9]{1,3} | "1000"'
        )
    else:
        box = {'type': 'array', 'items': {'type': 'integer'}, 'minItems': 4, 'maxItems': 4}
        schema = {'type': 'array', 'items': box, 'minItems': 3, 'maxItems': 3}
        body['response_format'] = {
            'type': 'json_schema', 'json_schema': {'name': 'boxes', 'schema': schema}
        }
    request = Request(
        f'http://127.0.0.1:{llama_port or 11434}/v1/chat/completions',
        data=json.dumps(body).encode(),
        headers={'Content-Type': 'application/json'},
    )
    with urlopen(request, timeout=timeout) as response:
        answer = json.load(response)['choices'][0]['message']['content']
        return json.loads(answer)


class _MotionHint(Node):
    """Limit inference to one outstanding request outside the sensor callback."""

    def __init__(self):
        super().__init__('motion_hint')
        self.model = self.declare_parameter('model', 'qwen3-vl:2b-instruct').value
        self.llama_port = self.declare_parameter('llama_port', 0).value
        self.timeout = self.declare_parameter('timeout_sec', 0.5).value
        self.target = self.declare_parameter('target', 'red objects').value
        self.bridge = CvBridge()
        self.frames = deque(maxlen=3)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.output = self.create_publisher(String, 'motion_hint', 5)
        self.create_subscription(Image, 'camera/image', self._receive, qos_profile_sensor_data)
        self.create_timer(0.05, self._poll)

    def _receive(self, image):
        ns = Time.from_msg(image.header.stamp).nanoseconds
        if self.frames and ns - self.frames[-1][0] < 150_000_000:
            return
        self.frames.append((ns, self.bridge.imgmsg_to_cv2(image, 'bgr8')))
        if self.job is None and len(self.frames) == 3 and ns - self.frames[0][0] < 800_000_000:
            self.stamps = [t for t, _ in self.frames]
            self.job = self.worker.submit(
                _locate, [f for _, f in self.frames], self.model, self.timeout,
                self.llama_port, self.target,
            )

    def _poll(self):
        if self.job is None or not self.job.done():
            return
        try:
            boxes = self.job.result()
            clearing = _clearing(boxes)
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            self.get_logger().warning(f'No motion estimate available: {error}',
                                      throttle_duration_sec=5.0)
            boxes = []
            clearing = False
        self.job = None
        data = {
            'id': 1,
            'stamp_ns': self.stamps[-1],
            'clearing': clearing,
            'frame_stamps_ns': self.stamps,
            'boxes': boxes,
        }
        self.output.publish(String(data=json.dumps(data)))


def main():
    """Run the optional hint publisher independently of navigation."""
    rclpy.init()
    node = _MotionHint()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
