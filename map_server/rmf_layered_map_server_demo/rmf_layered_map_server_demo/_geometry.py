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

"""Check whether an occupied map cell overlaps the remaining route."""

from math import atan2, cos, sin

import numpy as np


def _yaw_from_quaternion(quaternion):
    return atan2(
        2.0 * (
            quaternion.w * quaternion.z
            + quaternion.x * quaternion.y
        ),
        1.0 - 2.0 * (
            quaternion.y * quaternion.y
            + quaternion.z * quaternion.z
        ),
    )


def _occupied(grid, route, radius):
    """Match the executor's segment-to-cell distance test in grid coordinates."""
    info = grid.info
    yaw = _yaw_from_quaternion(info.origin.orientation)
    p = info.origin.position
    indices = np.flatnonzero(np.asarray(grid.data) > 50)
    cells = np.column_stack((indices % info.width, indices // info.width))
    rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
    centers = (cells + 0.5) * info.resolution
    local = (route - [p.x, p.y]) @ rotation
    half = info.resolution / 2
    blocked = np.zeros(len(centers), dtype=bool)
    corners = half * np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]])
    for a, b in zip(local, local[1:]):
        # Restrict the distance checks to the segment's expanded bounding box.
        low = np.minimum(a, b) - half
        high = np.maximum(a, b) + half
        indices = np.flatnonzero(((centers >= low - radius)
                                  & (centers <= high + radius)).all(axis=1))
        if not len(indices):
            continue
        c = centers[indices]
        # Separating axes for a segment and a box are x, y and the segment normal.
        normal = np.array([a[1] - b[1], b[0] - a[0]])
        hit = ((c >= low) & (c <= high)).all(axis=1)
        hit &= np.abs((c - a) @ normal) <= half * np.abs(normal).sum()
        for endpoint in (a, b):
            delta = np.maximum(np.abs(c - endpoint) - half, 0)
            hit |= np.linalg.norm(delta, axis=1) <= radius
        # Project all four corners onto this segment, including its endpoints.
        delta = b - a
        offsets = c[:, None, :] + corners - a
        t = np.clip(offsets @ delta / max(delta @ delta, 1e-12), 0, 1)
        distances = np.linalg.norm(offsets - t[..., None] * delta, axis=2)
        hit |= (distances <= radius).any(axis=1)
        blocked[indices] |= hit
    return centers[blocked] @ rotation.T + [p.x, p.y]
