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

"""Display the measured scan, robot, actor in the map frame."""

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from ._geometry import _yaw_from_quaternion
from ._junction import CART, PALLET, _details, _freight, _rgb, _solids, _trolley
from .replan_obstacle_demo import GOAL_MARKER_Z, _base_marker, star_marker, triangle_marker
from .replan_scenarios import JUNCTION_SCENARIO


def _marker(ns, index, kind, pos, size, color, alpha=1.0):
    m = _base_marker(index, ns, kind, (*_rgb(color), alpha))
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pos)
    m.scale.x, m.scale.y, m.scale.z = map(float, size)
    return m


def _boxes(ns, items, offset=(0, 0, 0)):
    for i, (pos, size, color) in enumerate(items):
        origin = tuple(a + b for a, b in zip(pos, offset, strict=True))
        yield _marker(ns, i, Marker.CUBE, origin, size, color)


def _text(name, text, pos, size, color):
    m = _marker(name, 0, Marker.TEXT_VIEW_FACING, pos, (0, 0, size), color)
    m.text = text
    return m


def _fixtures(obstacle):
    markers = list(_boxes('warehouse', [*_solids(), *_details()]))
    if obstacle == 'pallet':
        markers.extend(_boxes('pallet', _freight(), PALLET))
    elif obstacle == 'parked_trolley':
        markers.extend(_boxes('trolley', _trolley(), CART))
    robot = JUNCTION_SCENARIO.robots[0]
    goal = star_marker(0, *robot.goal, (0.03, 0.56, 0.52, 0.85))
    goal.pose.position.z = 0.014 - GOAL_MARKER_Z
    markers.append(goal)
    markers.append(_text('start', 'Pickup', (robot.pose[0], -1.28, 0.12), 0.38, '18485b'))
    markers.append(_text('destination', 'Dispatch', (robot.goal[0], -1.28, 0.12), 0.38, '18485b'))
    return MarkerArray(markers=markers)


def _actors(poses, meshes):
    robot = poses[0]
    x, y = robot.position.x, robot.position.y
    yaw = _yaw_from_quaternion(robot.orientation)
    markers = [triangle_marker(0, 'robot1', x, y, yaw, (0.03, 0.4, 0.8, 1.0))]
    if len(poses) > 1:
        visitor = poses[1]
        phase = ((0.97 if len(poses) == 3 else 0.5) - visitor.position.y) / 1.32
        name = f'walk{int(phase * 24) % 27}' if 0 < phase < 1.7 else 'idle0'
        person = _base_marker(0, 'visitor', Marker.MESH_RESOURCE, (0., 0., 0., 0.))
        person.mesh_resource = (meshes / f'{name}.dae').as_uri()
        person.mesh_use_embedded_materials = True
        person.pose = visitor
        markers.append(person)
    if len(poses) == 3:
        cart = poses[2].position
        markers.extend(_boxes('trolley', _trolley(), (cart.x, cart.y, cart.z)))
    return MarkerArray(markers=markers)


def _observation(update):
    pose = update.source.robot_pose
    origin = (pose.position.x, pose.position.y, 0.027)
    visible = _marker('scan', 0, Marker.TRIANGLE_LIST, origin, (1, 1, 1), '419bc7', 0.18)
    front = _marker('scan', 1, Marker.TRIANGLE_LIST, origin, (1, 1, 1), 'f59348', 0.34)
    hits = _marker('scan', 2, Marker.SPHERE_LIST, origin, (0.088, 0.088, 0.088), 'ee5714')
    for m in (visible, front, hits):
        m.pose.orientation = pose.orientation
    for patch in update.patches:
        for region in patch.regions:
            if patch.update_type == patch.UPDATE_CLEAR and len(region.points) == 6:
                _, _, x, y, u, v = region.points
                sector = front if x > abs(y) else visible
                sector.points.extend([Point(), Point(x=x, y=y), Point(x=u, y=v)])
            elif patch.update_type == patch.UPDATE_OBSTACLE and len(region.points) == 2:
                hits.points.append(Point(x=region.points[0], y=region.points[1], z=0.15))
    return MarkerArray(markers=[visible, front, hits])


def _route(plan):
    # Keep the route above the floor markings.
    path = _marker('robot1', 0, Marker.LINE_STRIP, (0, 0, 0.072), (0.105, 0, 0), '00ce39')
    path.header.stamp = plan.start_time
    path.points = [Point(x=float(wp.position[0]), y=float(wp.position[1])) for wp in plan.waypoints]
    return MarkerArray(markers=[path])
