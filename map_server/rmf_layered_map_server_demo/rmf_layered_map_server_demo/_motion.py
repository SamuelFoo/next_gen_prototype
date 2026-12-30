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

"""Geometry and policy comparison for the read-only blockage experiment."""

from dataclasses import dataclass
from math import atan2, cos, sin

import numpy as np


CELL = 0.05
TTL = 0.6


def transform_matrix(transform):
    """Convert a TF transform to a homogeneous matrix, retaining pitch and roll."""
    q = transform.rotation
    v = np.array([q.x, q.y, q.z])
    cross = np.cross(np.eye(3), v)
    matrix = np.eye(4)
    matrix[:3, :3] += 2 * (q.w * cross + cross @ cross)
    p = transform.translation
    matrix[:3, 3] = p.x, p.y, p.z
    return matrix


def project(scan, beam_transforms, camera_from_odom, projection, mask, instance_ids=False):
    """Group adjacent, depth-consistent masked beams and return debug pixels."""
    ranges = np.asarray(scan.ranges)
    beams = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min)
                           & (ranges < scan.range_max) & (ranges > 0.22))
    angles = scan.angle_min + beams * scan.angle_increment
    points = np.column_stack((ranges[beams] * np.cos(angles),
                              ranges[beams] * np.sin(angles),
                              np.zeros(len(beams)), np.ones(len(beams))))
    odom = (beam_transforms[beams] @ points[..., None])[..., 0]
    camera = odom @ camera_from_odom.T
    uvz = camera @ np.asarray(projection).reshape(3, 4).T
    visible = (camera[:, 2] > 0) & (uvz[:, 2] > 0)
    pixels = np.full((len(beams), 2), -1, dtype=int)
    pixels[visible] = np.floor(
        uvz[visible, :2] / uvz[visible, 2:] + 0.5).astype(int)
    u, v = pixels.T
    inside = (u >= 0) & (u < mask.shape[1]) & (v >= 0) & (v < mask.shape[0])
    labels = np.zeros(len(beams), dtype=int)
    labels[inside] = mask[v[inside], u[inside]]
    instances = {}
    for label in set(labels) - {0}:
        indices = np.flatnonzero(labels == label)
        ids = beams[indices]
        cuts = (np.diff(ids) > 1) | (np.abs(np.diff(ranges[ids])) > 0.25)
        groups = np.split(indices, np.flatnonzero(cuts) + 1)
        # A forward-facing target can straddle the seam of a full scan.
        if (len(groups) > 1 and ids[0] == 0 and ids[-1] == len(ranges) - 1
                and abs(angles[-1] - angles[0]) >= 2 * np.pi - 2 * abs(scan.angle_increment)
                and abs(ranges[0] - ranges[-1]) <= 0.25):
            groups[0] = np.concatenate((groups.pop(), groups[0]))
        groups = [g for g in groups if len(g) >= 3]
        # A walking person's hand and torso can give separate returns for one ID.
        if instance_ids and len(groups) > 1:
            group = np.concatenate(groups)
            if np.linalg.norm(np.ptp(odom[group, :2], axis=0)) <= 0.6:
                groups = [group]
        # Multiple plausible surfaces inside one silhouette are ambiguous.
        if len(groups) == 1:
            instances[int(label)] = odom[groups[0], :2]
    return instances, pixels[inside]


@dataclass
class _Track:
    """Keep history in odometry and the latest footprint and velocity in map."""

    stamp: float
    history: list
    cells: np.ndarray
    velocity: np.ndarray
    label: str
    received: float


def observe(previous, stamp, points, world, received):
    """Estimate velocity over a short window and require sustained stillness."""
    center = points.mean(axis=0)
    history = []
    if previous and 0 < stamp - previous.stamp <= TTL:
        dt = stamp - previous.stamp
        if np.linalg.norm(center - previous.history[-1][1]) <= 0.15 + 2.5 * dt:
            history = [(t, p) for t, p in previous.history if stamp - t <= 0.8]
    history.append((stamp, center))
    span = stamp - history[0][0]
    velocity = np.zeros(2)
    label = 'UNKNOWN'
    if len(history) >= 3 and span >= 0.2:
        velocity = (center - history[0][1]) / span
        if np.linalg.norm(velocity) >= 0.2:
            label = 'MOVING'
        elif span >= 0.5 and all(np.linalg.norm(p - center) <= 0.05 for _, p in history):
            label = 'STATIC'
    cells = (np.unique(np.floor(points / CELL), axis=0) + 0.5) * CELL
    rotation = world[:2, :2]
    return _Track(
        stamp, history, cells @ rotation.T + world[:2, 3],
        rotation @ velocity, label, received,
    )


def _distances(points, route):
    """Return each point's distance to the nearest remaining segment."""
    result = np.full(len(points), np.inf)
    for a, b in zip(route, route[1:]):
        delta = b - a
        t = np.clip((points - a) @ delta / max(delta @ delta, 1e-12), 0, 1)
        result = np.minimum(result, np.linalg.norm(points - a - t[:, None] * delta, axis=1))
    return result


def occupied(grid, route, radius):
    """Match the executor’s segment-to-cell distance test in grid coordinates."""
    info = grid.info
    q = info.origin.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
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
        for corner in corners:
            hit |= _distances(c + corner, (a, b)) <= radius
        blocked[indices] |= hit
    return centers[blocked] @ rotation.T + [p.x, p.y]


def recommend(tracks, blockers, resolution, route, radius, wait, hints):
    """Require every blocking cell to match an outward-moving footprint."""
    covered = np.zeros(len(blockers), dtype=bool)
    needs_hint = False
    for key, track in tracks.items():
        cells, velocity = track.cells, track.velocity
        hits = np.zeros(len(blockers), dtype=bool)
        for cell in cells:
            hits |= np.linalg.norm(blockers - cell, axis=1) <= resolution + CELL
        if not hits.any():
            continue
        covered |= hits
        if track.label == 'STATIC':
            return False, False
        if track.label == 'UNKNOWN':
            if key not in hints:
                return False, False
            needs_hint = True
        else:
            now = _distances(cells, route).min()
            soon = _distances(cells + velocity * min(wait, 0.2), route).min()
            end = _distances(cells + velocity * wait, route).min()
            if soon <= now or end <= radius + CELL:
                return False, False
    ready = bool(len(blockers) and covered.all())
    return ready and not needs_hint, ready


def outcomes(delays, clearance, observed):
    """Keep truncated recordings distinct from confirmed detours."""
    result = {}
    for policy, delay in delays.items():
        if clearance is not None and clearance <= delay and delay > 0:
            result[policy] = {'avoided': True, 'delay_s': clearance}
        elif observed >= delay:
            result[policy] = {'avoided': False, 'delay_s': delay}
        else:
            result[policy] = {'avoided': None, 'delay_s': None}
    return result
