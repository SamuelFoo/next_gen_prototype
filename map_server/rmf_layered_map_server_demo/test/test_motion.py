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

from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from rmf_layered_map_server_demo._motion import (
    observe, occupied, outcomes, project, recommend, transform_matrix,
)
from rmf_layered_map_server_demo.motion_hint import _clearing
from rmf_layered_map_server_demo.motion_replay import _Replay
from rmf_prototype_msgs.msg import Plan, PlanError, Progress, Waypoint
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_msgs.msg import TFMessage


def test_no_wait_for_unrelated_or_incoming_motion():
    route = np.array([[0., 0.], [4., 0.]])
    cells = np.array([[2., 0.3]])
    track = observe(None, 0, cells, np.eye(4), 0)
    track.velocity[1] = 0.4
    tracks = {1: track}

    def decision(blockers=cells):
        return recommend(tracks, blockers, 0.1, route, 0.5, 2, {1})

    assert decision() == (False, True)
    track.label = 'STATIC'
    assert decision() == (False, False)
    track.label = 'MOVING'
    assert decision() == (True, True)
    assert decision(np.array([[2., 0.3], [3., 0.]])) == (False, False)
    track.velocity[1] = -0.6
    assert decision() == (False, False)


def test_truncated_recording_cannot_confirm_a_detour():
    assert outcomes({'wait': 2}, None, 1)['wait']['avoided'] is None
    assert outcomes({'wait': 2}, 3, 3)['wait'] == {'avoided': False, 'delay_s': 2}


def _transform(parent, child):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.rotation.w = 1.
    return msg


def _sensors():
    tf = _transform('odom', 'optical')
    q = tf.transform.rotation
    q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
    tf.transform.translation.z = 0.3
    laser = _transform('odom', 'laser')
    laser.transform.translation.z = 0.2
    yield 'inner/tf_static', TFMessage(transforms=[_transform('map', 'odom'), tf, laser])
    info = CameraInfo(width=80, height=60)
    info.header.frame_id = 'optical'
    info.p = [40., 0., 40., 0., 0., 40., 30., 0., 0., 0., 1., 0.]
    yield 'inner/camera/info', info
    for i in range(4):
        pixels = np.zeros((60, 80, 3), dtype=np.uint8)
        pixels[:, :, 0] = 255
        image = CvBridge().cv2_to_imgmsg(pixels, 'rgb8')
        image.header.frame_id = 'optical'
        image.header.stamp.sec = 1
        image.header.stamp.nanosec = i * 100000000
        yield 'inner/camera/image', image
        scan = LaserScan(range_max=10., angle_min=0.05 * i, angle_increment=0.01,
                         ranges=[2.0] * 5)
        scan.header.frame_id = 'laser'
        scan.header.stamp.sec = 1
        scan.header.stamp.nanosec = i * 100000000
        yield 'inner/scan', scan


def test_projection_and_depth_discontinuity():
    events = list(_sensors())
    camera = np.linalg.inv(transform_matrix(events[0][1].transforms[1].transform))
    scan = events[3][1]
    mask = np.ones((60, 80), dtype=np.uint8)
    scan.ranges = [2., 2., 2., 4., 4., 4.]
    matrices = np.broadcast_to(np.eye(4), (6, 4, 4))
    groups, pixels = project(scan, matrices, camera, events[1][1].p, mask)
    assert not groups and tuple(pixels[0]) == (40, 36)
    assert not project(scan, matrices, camera, events[1][1].p, mask, instance_ids=True)[0]

    # A hand can be separated from the torso by a gap in the laser returns.
    scan.ranges = [2., 2., 2., float('inf'), 2.1, 2.1, 2.1]
    poses = np.broadcast_to(np.eye(4), (7, 4, 4))
    assert not project(scan, poses, camera, events[1][1].p, mask)[0]
    groups, _ = project(scan, poses, camera, events[1][1].p, mask, instance_ids=True)
    assert len(groups[1]) == 6

    scan.ranges = [2., 2., float('inf'), float('nan'), 2., 2.]
    scan.angle_increment = 0.01
    assert not project(scan, matrices, camera, events[1][1].p, mask)[0]


@pytest.mark.parametrize('missing', ['tf', 'mask', 'skew'])
def test_unmatched_sensor_data(missing):
    replay = _Replay(0.5, 2, missing == 'mask')
    for topic, msg in _sensors():
        if topic == 'inner/tf_static' and missing == 'tf':
            continue
        if topic == 'inner/scan' and missing == 'skew':
            msg.header.stamp.sec += 1
        assert not list(replay.receive(topic, msg, 1.0))


def _recording():
    yield from _sensors()
    plan = Plan(waypoints=[Waypoint(position=[0., 0.]), Waypoint(position=[4., 0.])])
    yield 'plan', plan
    yield 'plan/progress', Progress(plan_id=plan.plan_id)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 40, 10, 0.1
    grid.data = [0] * 400
    grid.data[139] = 100
    yield '/map', grid
    error = PlanError(plan_id=plan.plan_id)
    error.error.code = PlanError.CODE_PATH_BLOCKED
    error.error.message = 'Nav2 abort'
    yield 'plan/error', error
    error.error.message = 'Updated map blocks the remaining route for robot1'
    yield 'plan/error', error
    replacement = Plan()
    replacement.plan_id.plan_version = 1
    yield 'plan', replacement
    yield '/map', grid
    grid.data[139] = 0
    yield '/map', grid


def test_clearance_uses_original_route_after_plan_replacement():
    replay = _Replay(0.5, 2.)
    for i, (topic, msg) in enumerate(_recording()):
        list(replay.receive(topic, msg, i * 0.05))
    report, = replay.reports
    assert report['version'] == 0
    assert report['clearance'] == pytest.approx(0.15)
    assert report['delays']['tracker'] == 2.


def test_cell_distance_and_rotated_origin():
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 1.
    grid.data = [51]
    grid.info.origin.position.x = 2.
    grid.info.origin.orientation.w = grid.info.origin.orientation.z = 0.5**0.5
    route = np.array([[0., 1.5], [3., 1.5]])
    assert not len(occupied(grid, route, 0.49))
    assert np.allclose(occupied(grid, route, 0.51), [[1.5, 0.5]])
    assert len(occupied(grid, route - [0., 1.], 0.))
    grid.data = [50]
    assert not len(occupied(grid, route, 2.))


def test_late_evidence_cannot_change_report():
    replay = _Replay(0.5, 2)
    for topic, msg in _recording():
        if topic == 'plan/error' and msg.error.message.startswith('Updated'):
            track = replay.tracks[1]
            track.label = 'UNKNOWN'
            list(replay.receive(topic, msg, 1.0))
            replay.hints[1] = (1.3, 1.05)
            list(replay.receive(topic, msg, 1.1))
            list(replay.receive(topic, msg, 2.0))
            break
        list(replay.receive(topic, msg, 1.0))
    assert [r['delays']['assisted'] for r in replay.reports] == [0, 2, 0]
    assert [r['delays']['tracker'] for r in replay.reports] == [0, 0, 0]


def test_turning_robot_sees_stationary_parcel():
    events = list(_sensors())
    scan = events[3][1]
    info = events[1][1]
    mask = np.full((60, 80), 7, dtype=np.uint16)
    optical = transform_matrix(events[0][1].transforms[1].transform)
    track = None
    for i in range(8):
        angle = i * 0.06
        c, s = np.cos(angle), np.sin(angle)
        pose = np.eye(4)
        pose[:2, :2] = [[c, -s], [s, c]]
        scan.angle_min = -angle - 0.02
        beams = np.broadcast_to(pose, (5, 4, 4))
        groups, _ = project(scan, beams, np.linalg.inv(pose @ optical), info.p, mask)
        track = observe(track, i * 0.1, groups[7], np.eye(4), i * 0.1)
    assert track.label == 'STATIC'


def test_scan_seam():
    events = list(_sensors())
    scan = events[3][1]
    scan.ranges = [2., 2.] + [float('inf')] * 356 + [2., 2.]
    scan.angle_increment = 2 * np.pi / 360
    camera = np.linalg.inv(transform_matrix(events[0][1].transforms[1].transform))
    groups, _ = project(scan, np.broadcast_to(np.eye(4), (360, 4, 4)),
                        camera, events[1][1].p, np.ones((60, 80), dtype=np.uint8))
    assert len(groups[1]) == 4


def test_clipped_panel_can_appear_to_move_clear():
    boxes = [[143, 0, 315, 685], [488, 0, 660, 685], [860, 0, 999, 685]]
    assert not _clearing(boxes)
    # The same leading edge and a fully visible narrow object.
    assert _clearing([[143, 0, 223, 685], [488, 0, 568, 685], [860, 0, 940, 685]])
