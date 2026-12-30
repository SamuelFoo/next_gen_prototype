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

from math import atan2, cos, sin

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from ._junction import CART, PALLET, SIGN, _details, _freight, _rgb, _solids, _trolley
from .replan_obstacle_demo import GOAL_MARKER_Z, star_marker


def _marker(ns, index, kind, pos, size, color, alpha=1.0, yaw=0):
    m = Marker(ns=ns, id=index, type=kind)
    m.header.frame_id = 'map'
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pos)
    m.pose.orientation.z, m.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
    m.scale.x, m.scale.y, m.scale.z = map(float, size)
    m.color.r, m.color.g, m.color.b = _rgb(color)
    m.color.a = alpha
    return m


def _mesh(ns, index, resource, pos, scale, angle):
    m = _marker(ns, index, Marker.MESH_RESOURCE, pos, (scale,) * 3, '000000', 0.0, angle)
    m.mesh_resource = resource
    m.mesh_use_embedded_materials = True
    return m


def _boxes(ns, items, offset=(0, 0, 0)):
    for i, (pos, size, color) in enumerate(items):
        origin = tuple(a + b for a, b in zip(pos, offset, strict=True))
        yield _marker(ns, i, Marker.CUBE, origin, size, color)


def _panels(name, items):
    # RViz's single directional light leaves the west face black. Assign vertex
    # colors to the six faces of the metal panels, with the top most exposed.
    m = _marker(name, 0, Marker.TRIANGLE_LIST, (0, 0, 0), (1, 1, 1), 'ffffff')
    for (x, y, z), (dx, dy, dz), color in items:
        vertices = [
            Point(x=x + u * dx / 2, y=y + v * dy / 2, z=z + w * dz / 2)
            for w in (-1, 1)
            for v in (-1, 1)
            for u in (-1, 1)
        ]
        for (a, b, c, d), light in (
            ((0, 1, 5, 4), 0.79),
            ((2, 6, 7, 3), 0.70),
            ((0, 4, 6, 2), 0.93),
            ((1, 3, 7, 5), 0.81),
            ((4, 5, 7, 6), 1),
            ((0, 2, 3, 1), 0.62),
        ):
            r, g, blue = _rgb(color)
            tint = ColorRGBA(r=r * light, g=g * light, b=blue * light, a=1.0)
            for j in (a, b, c, a, c, d):
                m.points.append(vertices[j])
                m.colors.append(tint)
    return m


def _text(name, text, pos, size, color):
    m = _marker(name, 0, Marker.TEXT_VIEW_FACING, pos, (0, 0, size), color)
    m.text = text
    return m


def _fixtures(obstacle):
    markers = [
        _panels('racks', _solids()),
        *_boxes('details', _details()),
        _mesh('sign', 0, 'package://rmf_layered_map_server_demo/models/junction/dispatch.dae',
              SIGN, 1.0, 0),
    ]
    if obstacle == 'pallet':
        markers.extend(_boxes('pallet', _freight(), PALLET))
    elif obstacle == 'parked_trolley':
        markers.extend(_boxes('trolley', _trolley(), CART))
    goal = star_marker(0, 7.5, 0.5, (0.03, 0.56, 0.52, 0.85))
    goal.pose.position.z = 0.014 - GOAL_MARKER_Z
    markers.append(goal)
    markers.append(_text('destination', 'Dispatch', (7.5, -0.75, 0.12), 0.38, '18485b'))
    markers.append(_text('start', 'Pickup', (-7.5, -0.75, 0.12), 0.38, '18485b'))
    return MarkerArray(markers=markers)


def _actors(poses, meshes):
    robot = poses[0]
    x, y, z = robot.position.x, robot.position.y, robot.position.z
    q = robot.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    markers = []
    if len(poses) > 1:
        visitor = poses[1]
        pos = visitor.position
        phase = ((0.97 if len(poses) == 3 else 0.5) - pos.y) / 1.32
        name = f'walk{int(phase * 24) % 27}' if 0 < phase < 1.7 else 'idle0'
        person = _mesh('visitor', 0, (meshes / f'{name}.dae').as_uri(), (0, 0, 0), 1., 0)
        person.pose = visitor
        markers.append(person)
    if len(poses) == 3:
        cart = _panels('trolley', _trolley())
        cart.pose = poses[2]
        markers.append(cart)

    def at(forward, lateral, up):
        return (
            x + forward * cos(yaw) - lateral * sin(yaw),
            y + forward * sin(yaw) + lateral * cos(yaw),
            z + up,
        )

    for i, (part, u, v, h) in enumerate(
        [
            ('waffle_base', -0.064, 0, 0.0),
            ('lds', -0.064, 0, 0.121),
            ('tire', 0, 0.144, 0.023),
            ('tire', 0, -0.144, 0.023),
        ]
    ):
        uri = f'package://nav2_minimal_tb3_sim/models/turtlebot3_model/meshes/{part}.dae'
        markers.append(_mesh('robot1', i, uri, at(u, v, h), 0.001, yaw))
    markers.extend(
        [
            _marker(
                'camera',
                0,
                Marker.CUBE,
                at(0.097, 0, 0.36),
                (0.031, 0.036, 0.56),
                '405463',
                yaw=yaw,
            ),
            _marker(
                'camera',
                1,
                Marker.CUBE,
                at(0.113, 0, 0.65),
                (0.066, 0.15, 0.065),
                '276caa',
                yaw=yaw,
            ),
            _marker('base', 0, Marker.CYLINDER, (x, y, 0.046), (0.70, 0.70, 0.02), '0878cb', 0.80),
            _text('name', 'robot1', (x, y, 1.06), 0.35, '09559c'),
        ]
    )
    tip = _marker('heading', 0, Marker.TRIANGLE_LIST, (x, y, 0.064), (1, 1, 1), '0066b9', yaw=yaw)
    tip.points = [Point(x=a, y=b) for a, b in [(0.3, -0.18), (0.64, 0.0), (0.3, 0.18)]]
    markers.append(tip)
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


def _route(path):
    # Lift and thicken a copy of the actual RMF line so it clears the floor paint.
    path.pose.position.z = 0.072
    path.scale.x = 0.105
    path.color.r, path.color.g, path.color.b = _rgb('00ce39')
    return MarkerArray(markers=[path])
