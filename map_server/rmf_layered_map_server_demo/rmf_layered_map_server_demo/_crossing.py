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

"""Gazebo system for the junction crossing."""

from datetime import timedelta
from math import pi

from gz.math import Pose3d
from gz.msgs.pose_v_pb2 import Pose_V
from gz.sim import Actor, Link, Model, World
from gz.transport import Node


class _Crossing:
    """Drive the crossing from robot progress and simulation time."""

    def configure(self, entity, sdf, ecm, event_mgr):
        """Find the fixtures in the junction world."""
        self.world = World(entity)
        self.robot = None
        self.start = None
        self.next_frame = timedelta()
        self.node = Node()
        self.poses = self.node.advertise('/aisle/scene', Pose_V)

    def pre_update(self, info, ecm):
        """Start the pedestrian after robot1 has left the pickup point."""
        if info.paused or info.sim_time < self.next_frame:
            return
        self.next_frame = info.sim_time + timedelta(milliseconds=30)
        if self.robot is None:
            model = Model(self.world.model_by_name(ecm, 'robot1'))
            if not model.valid(ecm):
                return
            self.robot = Link(model.canonical_link(ecm))
            self.visitor = Actor(self.world.actor_by_name(ecm, 'visitor'))
            self.cart = Model(self.world.model_by_name(ecm, 'trolley'))
        robot = self.robot.world_pose(ecm)
        if robot is None:
            return

        poses = [robot]
        if self.visitor.valid(ecm):
            pushing = self.cart.valid(ecm)
            if self.start is None and robot.x() > -7.18:
                self.start = info.sim_time + timedelta(seconds=3.18 if pushing else 4)
            elapsed = (info.sim_time - self.start).total_seconds() if self.start else 0
            phase = min(1.7, max(0., elapsed))
            walking = 0 < phase < 1.7
            y = (0.97 if pushing else 0.5) - 1.32 * phase
            person = Pose3d(-2.5, y, 0, 0, 0, -pi / 2)
            self.visitor.set_trajectory_pose(ecm, person)
            self.visitor.set_animation_name(ecm, 'walk' if walking else 'idle')
            self.visitor.set_animation_time(
                ecm, timedelta(seconds=phase) if walking else info.sim_time
            )
            poses.append(person)
            if pushing:
                cart = Pose3d(-2.5, y - 0.77, 0, 0, 0, 0)
                self.cart.set_world_pose_cmd(ecm, cart)
                poses.append(cart)

        # Only the visualization uses ground truth. Navigation uses the sensors.
        scene = Pose_V()
        scene.header.stamp.sec = info.sim_time.seconds
        scene.header.stamp.nsec = info.sim_time.microseconds * 1000
        scene.header.data.add(key='frame_id', value=['map'])
        for pose in poses:
            item = scene.pose.add()
            item.position.x = pose.x()
            item.position.y = pose.y()
            item.position.z = pose.z()
            q = pose.rot()
            item.orientation.x = q.x()
            item.orientation.y = q.y()
            item.orientation.z = q.z()
            item.orientation.w = q.w()
        self.poses.publish(scene)


def get_system():
    """Create the system for Gazebo's Python loader."""
    return _Crossing()
