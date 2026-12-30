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

"""Replay one robot's recorded sensor and plan events in receipt order."""

import argparse
from collections import deque
import json
import sys

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from rmf_prototype_msgs.msg import PlanError
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformException
from visualization_msgs.msg import Marker, MarkerArray

from ._motion import (
    CELL, observe, occupied, outcomes, project, recommend, transform_matrix, TTL,
)


_COLORS = {'MOVING': (1.0, 0.5, 0.0), 'STATIC': (0.1, 0.4, 1.0),
           'UNKNOWN': (0.6, 0.6, 0.6)}


def _stamp(msg):
    """Return sensor time in nanoseconds."""
    return Time.from_msg(msg.header.stamp).nanoseconds


def _red_mask(rgb):
    """Segment the single red Gazebo prop for recordings without instance masks."""
    r, g, b = rgb.astype(float).transpose(2, 0, 1)
    return ((r > 70) & (r > 2 * g) & (r > 2 * b)).astype(np.uint8)


def _markers(tracks, time):
    """Draw only measured cells and expire them even when scans stop."""
    result = MarkerArray()
    for key, track in tracks.items():
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = time
        marker.ns = 'motion'
        marker.id = key
        marker.type = Marker.CUBE_LIST
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = CELL
        marker.scale.z = 0.1
        marker.color.r, marker.color.g, marker.color.b = _COLORS[track.label]
        marker.color.a = 1.0
        marker.lifetime.nanosec = int(TTL * 1e9)
        marker.points = [Point(x=float(x), y=float(y), z=0.25) for x, y in track.cells]
        result.markers.append(marker)
    return result


class _Replay:
    """Keep sensor state separate from frozen report decisions."""

    def __init__(self, radius, wait, use_masks=False):
        self.radius = radius
        self.wait = wait
        self.use_masks = use_masks
        self.tf = Buffer()
        self.bridge = CvBridge()
        self.images = deque(maxlen=12)
        self.masks = deque(maxlen=12)
        self.scans = deque(maxlen=5)
        self.info = self.plan = self.grid = None
        self.tracks = {}
        self.hints = {}
        self.reports = []
        self.frames = 0
        self.latest = 0
        self.reached = None

    def _matrix(self, target, source, ns):
        transform = self.tf.lookup_transform(target, source, Time(nanoseconds=ns))
        return transform_matrix(transform.transform)

    def _fuse(self, scan, image, mask_msg, now):
        ns = _stamp(scan)
        step = scan.time_increment * 1e9
        frame = scan.header.frame_id
        count = len(scan.ranges)
        if step:
            transforms = np.array([self._matrix('odom', frame, ns + round(i * step))
                                   for i in range(count)])
        else:
            transforms = np.broadcast_to(self._matrix('odom', frame, ns), (count, 4, 4))
        camera = self._matrix(image.header.frame_id, 'odom', _stamp(image))
        world = self._matrix('map', 'odom', ns)
        rgb = self.bridge.imgmsg_to_cv2(image, 'rgb8').copy()
        mask = self.bridge.imgmsg_to_cv2(mask_msg) if mask_msg else _red_mask(rgb)
        if mask.shape != rgb.shape[:2] or mask.dtype not in (np.uint8, np.uint16):
            raise ValueError('Expected aligned mono8 or mono16 instance IDs')
        groups, pixels = project(scan, transforms, camera, self.info.p, mask, self.use_masks)
        observed = {}
        for key, points in groups.items():
            observed[key] = observe(self.tracks.get(key), ns / 1e9, points, world, now)
        self.tracks.update(observed)
        self.tracks = {k: v for k, v in self.tracks.items() if ns / 1e9 - v.stamp <= TTL}
        self.latest = ns
        self.frames += 1
        for pixel in pixels:
            cv2.circle(rgb, tuple(pixel), 2, (0, 255, 0), -1)
        overlay = self.bridge.cv2_to_imgmsg(rgb, 'rgb8')
        overlay.header = image.header
        return _markers(observed, scan.header.stamp), overlay

    def _pending(self, now):
        while self.scans and self.info and self.images:
            scan, received = self.scans[0]
            ns = _stamp(scan)
            if ns <= self.latest or now - received > 0.25 or len(scan.ranges) == 0:
                self.scans.popleft()
                continue
            image = min(self.images, key=lambda img: abs(_stamp(img) - ns))
            mask = next((m for m in self.masks if m.header == image.header), None)
            if (abs(_stamp(image) - ns) > 75_000_000 or not _stamp(image)
                    or image.header.frame_id != self.info.header.frame_id
                    or (image.width, image.height) != (self.info.width, self.info.height)
                    or self.use_masks and mask is None):
                return
            try:
                yield self._fuse(scan, image, mask, now)
            except TransformException:
                return  # Retry only when more recorded data has arrived.
            self.scans.popleft()

    def _report(self, error, now):
        if (error.error.code != PlanError.CODE_PATH_BLOCKED
                or not error.error.message.startswith('Updated map blocks the remaining route')):
            return
        if (not self.plan or self.plan.plan_id != error.plan_id
                or self.reached is None or not self.grid):
            print('Skipping report without matching plan, progress and map', file=sys.stderr)
            return
        route = np.array([wp.position for wp in self.plan.waypoints[self.reached:]])
        if len(route) < 2:
            return
        blockers = occupied(self.grid, route, self.radius)
        if len(blockers) == 0:
            print('Skipping report without recorded map overlap', file=sys.stderr)
            return
        tracks = {k: v for k, v in self.tracks.items() if now - v.received <= TTL}
        hints = set()
        for key, track in tracks.items():
            if key in self.hints:
                stamp, received = self.hints[key]
                if (now - received <= TTL and track.history[0][0] <= stamp <= track.stamp
                        and track.stamp - stamp <= TTL):
                    hints.add(key)
        moving, assisted = recommend(
            tracks, blockers, self.grid.info.resolution, route, self.radius, self.wait, hints
        )
        self.reports.append({
            'time': now,
            'version': error.plan_id.plan_version,
            'session': bytes(error.plan_id.destination_session.uuid).hex(),
            'route': route,
            'delays': {
                'baseline': 0,
                'fixed': self.wait,
                'tracker': self.wait if moving else 0,
                'assisted': self.wait if assisted else 0,
            },
            'clearance': None,
            'observed': 0,
            'labels': {key: track.label for key, track in tracks.items()},
            'blocked_cells': len(blockers),
        })

    def receive(self, topic, msg, now):
        """Consume an event without looking ahead for transforms or labels."""
        if topic in ('inner/tf_static', 'inner/tf'):
            static = topic == 'inner/tf_static'
            setter = self.tf.set_transform_static if static else self.tf.set_transform
            for transform in msg.transforms:
                setter(transform, 'bag')
        elif topic == 'inner/scan':
            self.scans.append((msg, now))
        elif topic == 'inner/camera/image':
            self.images.append(msg)
        elif topic == 'inner/camera/masks':
            self.masks.append(msg)
        elif topic == 'inner/camera/info':
            self.info = msg
        elif topic == 'inner/motion_hint':
            hint = json.loads(msg.data)
            if hint['clearing'] is True:
                self.hints[hint['id']] = hint['stamp_ns'] / 1e9, now
            else:
                self.hints.pop(hint['id'], None)
        elif topic == 'plan':
            if not self.plan or self.plan.plan_id != msg.plan_id:
                self.reached = None
            self.plan = msg
        elif topic == 'plan/progress':
            if self.plan and self.plan.plan_id == msg.plan_id:
                self.reached = max(self.reached or 0, msg.reached_waypoint)
        elif topic == 'plan/error':
            self._report(msg, now)
        elif topic == '/map':
            if (msg.header.frame_id != 'map' or msg.info.resolution <= 0
                    or len(msg.data) != msg.info.width * msg.info.height or len(msg.data) == 0):
                return ()
            self.grid = msg
            for record in self.reports:
                if record['clearance'] is None:
                    record['observed'] = now - record['time']
                    if not len(occupied(msg, record['route'], self.radius)):
                        record['clearance'] = record['observed']
        return self._pending(now)


def _run(args):
    """Write a visualization bag and one JSON summary per original report."""
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=args.input), bag.ConverterOptions('', ''))
    prefix = '/' + args.robot + '/'
    topics = {prefix + name: name for name in (
        'inner/tf', 'inner/tf_static', 'inner/scan', 'inner/camera/image',
        'inner/camera/info', 'inner/camera/masks', 'inner/motion_hint',
        'plan', 'plan/progress', 'plan/error')}
    topics['/map'] = '/map'
    topics['/replan_scenario/markers'] = 'scenario'
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in topics}
    reader.set_filter(bag.StorageFilter(topics=list(topics)))
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=args.output, storage_id='mcap'),
                bag.ConverterOptions('', ''))
    for i, (name, kind) in enumerate([
        ('/motion/tracks', 'visualization_msgs/msg/MarkerArray'),
        ('/motion/projection', 'sensor_msgs/msg/Image'),
        ('/motion/map', 'nav_msgs/msg/OccupancyGrid'),
        ('/motion/route', 'visualization_msgs/msg/Marker'),
        ('/motion/scenario', 'visualization_msgs/msg/MarkerArray'),
    ]):
        writer.create_topic(bag.TopicMetadata(id=i, name=name, type=kind,
                                              serialization_format='cdr'))
    replay = _Replay(args.radius, args.wait, args.masks)
    while reader.has_next():
        topic, data, ns = reader.read_next()
        if topic == '/map':
            writer.write('/motion/map', data, ns)
        elif topics[topic] == 'scenario':
            writer.write('/motion/scenario', data, ns)
            continue
        previous_count = len(replay.reports)
        msg = deserialize_message(data, types[topic])
        for markers_msg, overlay in replay.receive(topics[topic], msg, ns / 1e9):
            writer.write('/motion/tracks', serialize_message(markers_msg), ns)
            writer.write('/motion/projection', serialize_message(overlay), ns)
        if len(replay.reports) > previous_count:
            route = Marker()
            route.header.frame_id = 'map'
            route.type = Marker.LINE_STRIP
            route.pose.orientation.w = 1.0
            route.scale.x = 0.05
            # Show the assisted policy at the report, before later map updates.
            waiting = replay.reports[-1]['delays']['assisted'] > 0
            route.color.r, route.color.g, route.color.b = (
                (0.95, 0.60, 0.0) if waiting else (0.46, 0.21, 0.75)
            )
            route.color.a = 1.0
            route.points = [Point(x=float(x), y=float(y), z=0.3)
                            for x, y in replay.reports[-1]['route']]
            writer.write('/motion/route', serialize_message(route), ns)
    print(f'Fused scans: {replay.frames}, reports: {len(replay.reports)}', file=sys.stderr)
    for record in replay.reports:
        record['route'] = record['route'].tolist()
        record['policies'] = outcomes(record.pop('delays'), record['clearance'],
                                      record.pop('observed'))
        print(json.dumps(record))


def main():
    """Compare policies on a single robot's bag."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input')
    parser.add_argument('output')
    parser.add_argument('--robot', default='robot1')
    parser.add_argument('--radius', type=float, default=0.49)
    parser.add_argument('--wait', type=float, default=2.0)
    parser.add_argument('--masks', action='store_true')
    args = parser.parse_args()
    if not (0 < args.wait <= 10 and 0 < args.radius < np.inf):
        parser.error('Require 0 < wait <= 10 seconds and a positive finite radius')
    rclpy.init(args=[])
    try:
        _run(args)
    finally:
        rclpy.shutdown()
