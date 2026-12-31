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

"""The simulation and the RViz scene share dimensions, poses and materials."""

import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image
import yaml

from ._visitor import _visitor_assets

_RACKS = (-6.52, -1.01, 2.17, 7.45)
PALLET = (-2.5, 0.5, 0)
CART = (-2.5, 0.20, 0)


def _rgb(color):
    return tuple(c / 255 for c in bytes.fromhex(color))


def _freight():
    # A pallet with three rows of cartons and two straps.
    for y in (-0.68, 0, 0.68):
        yield (0, y, 0.045), (0.61, 0.15, 0.09), 'ae7949'
    yield (0, 0, 0.107), (0.61, 1.54, 0.034), 'd9a366'
    for row, color in enumerate(('d09954', 'd6a260', 'c28a48')):
        z = row * 0.37 + 0.31
        for y in (-0.37, 0.37):
            yield (0, y, z), (0.59, 0.73, 0.364), color
            yield (-0.296, y, z), (0.006, 0.22, 0.105), 'fffbec'
    for y in (-0.54, 0.54):
        yield (0, y, 0.68), (0.61, 0.047, 1.12), '284655'


def _trolley():
    yield (0, 0, 0.18), (0.58, 0.84, 0.09), '2079b4'
    for x in (-0.235, 0.235):
        for y in (-0.32, 0.32):
            yield (x, y, 0.075), (0.09, 0.13, 0.15), '272e38'
        yield (x, 0.38, 0.65), (0.045, 0.045, 0.94), '89949e'
    yield (0, 0.38, 1.12), (0.54, 0.06, 0.06), '283342'
    for y in (-0.21, 0.15):
        yield (0, y, 0.42), (0.50, 0.34, 0.39), 'ba844a'
        yield (0, y, 0.42), (0.51, 0.06, 0.40), 'e9ba7b'


# Only the permanent fixtures go on the prior map.
def _solids():
    yield (9.18, 0.5, 0.36), (0.61, 2.98, 0.72), '557485'
    yield (0, 1.95, 0.58), (8.6, 1.4, 1.16), '476681'
    for x, length in ((-5.9, 5.2), (3.4, 10.2)):
        yield (x, -0.5, 0.56), (length, 0.5, 1.12), '476681'
    yield (0, -2.8, 0.55), (17, 0.6, 1.1), '476681'
    for x in _RACKS:
        yield (x, 5.42, 0.14), (2.56, 1.01, 0.28), '365970'


def _details():
    for i, x in enumerate(_RACKS):
        y = 5.42
        height = 2.3
        for u in (-1.24, 1.24):
            for v in (-0.46, 0.46):
                yield (x + u, y + v, height / 2), (0.085, 0.085, height), '225078'
        for row in range(3):
            z = 0.25 + 0.66 * row
            yield (x, y, z), (2.51, 1.0, 0.09), 'e27437'
            for j in range(4):
                a = x - 0.88 + 0.59 * j
                h = (0.39, 0.48, 0.32)[(i + j + row) % 3]
                color = ('c79866', '74a5b2', 'd9b386', 'd09c69', '568a9a')[(i + j + row) % 5]
                yield (a, y, z + h / 2 + 0.05), (0.57, 0.84, h), color
    # Mark the crossing.
    for j in range(-4, 5):
        yield (-2.5, 0.50 + j * 0.50, 0.002), (1.36, 0.228, 0.004), 'e4e9e7'


def _model(world, name, origin, boxes, collisions=()):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, origin)) + ' 0 0 0'
    link = ET.SubElement(model, 'link', name='body')
    for tag, items in (('visual', boxes), ('collision', collisions)):
        for i, (pos, size, color) in enumerate(items):
            part = ET.SubElement(link, tag, name=f'{tag}{i}')
            ET.SubElement(part, 'pose').text = ' '.join(map(str, pos)) + ' 0 0 0'
            shape = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
            ET.SubElement(shape, 'size').text = ' '.join(map(str, size))
            if tag == 'visual':
                material = ET.SubElement(part, 'material')
                for key in ('ambient', 'diffuse'):
                    ET.SubElement(material, key).text = ' '.join(map(str, _rgb(color))) + ' 1'


def _add_warehouse(world):
    scene = ET.SubElement(world, 'scene')
    ET.SubElement(scene, 'ambient').text = '0.59 0.61 0.65 1'
    ET.SubElement(scene, 'background').text = '0.78 0.84 0.86 1'
    ET.SubElement(scene, 'shadows').text = 'true'
    world.find('light/diffuse').text = '0.69 0.66 0.60 1'
    world.find('light/direction').text = '0.48 0.32 -0.93'
    for tag in ('ambient', 'diffuse'):
        world.find(f".//model[@name='ground_plane']//{tag}").text = '0.45 0.49 0.51 1'
    racks = list(_solids())
    _model(world, 'warehouse', (0, 0, 0), [*racks, *_details()], racks)
    ceiling = [((0, 0, 3.8), (20, 16, 0.1), 'c5d0d4')]
    for x in range(-8, 9, 3):
        ceiling.append(((x, 0.5, 3.7), (0.45, 2, 0.08), 'ffffff'))
    _model(world, 'ceiling', (0, 0, 0), ceiling)
    for visual in world.findall("model[@name='ceiling']/link/visual"):
        ET.SubElement(visual, 'cast_shadows').text = 'false'


def _prepare_junction(share, directory, obstacle, default_params):
    tree = ET.parse(Path(share) / 'worlds/single_room.sdf')
    world = tree.getroot().find('world')
    _add_warehouse(world)
    if obstacle in ('moving_trolley', 'parked_trolley'):
        _model(world, 'trolley', CART, _trolley(), [((0, 0, 0.4), (0.58, 0.84, 0.8), '')])
    if obstacle == 'pallet':
        _model(world, 'pallet', PALLET, _freight(), [((0, 0, 0.62), (0.61, 1.54, 1.24), '')])
    if obstacle in ('pedestrian', 'moving_trolley'):
        meshes = _visitor_assets()
        actor = ET.SubElement(world, 'actor', name='visitor')
        skin = ET.SubElement(actor, 'skin')
        ET.SubElement(skin, 'filename').text = str(meshes / 'MaleVisitorPhoneWalk.dae')
        for mode in ('walk', 'idle'):
            animation = ET.SubElement(actor, 'animation', name=mode)
            mesh = meshes / f'MaleVisitorPhone{mode.title()}.dae'
            ET.SubElement(animation, 'filename').text = str(mesh)
            ET.SubElement(animation, 'interpolate_x').text = 'false'
    plugin = ET.SubElement(
        world, 'plugin', filename='gz-sim-python-system-loader-system',
        name='gz::sim::systems::PythonSystemLoader',
    )
    ET.SubElement(plugin, 'module_name').text = 'rmf_layered_map_server_demo._crossing'
    tree.write(directory / 'junction.sdf')

    maps = Path(share) / 'maps'
    shutil.copy(maps / 'single_room.yaml', directory)
    grid = Image.open(maps / 'single_room.png').convert('L')
    for (x, y, _), (dx, dy, _), _ in _solids():
        u, v = round(10 * (x + 10 - dx / 2)), round(10 * (8 - y - dy / 2))
        grid.paste(0, (u, v, u + round(dx * 10), v + round(dy * 10)))
    grid.save(directory / 'single_room.png')

    # Keep Nav2's speed limits consistent with the distance to the crossing.
    params = yaml.safe_load(Path(default_params).read_text())
    params['amcl']['ros__parameters'].update(
        update_min_d=0.05, update_min_a=0.05, alpha1=0.02, alpha2=0.02, alpha3=0.02, alpha4=0.02,
    )
    control = params['controller_server']['ros__parameters']
    control['general_goal_checker']['yaw_goal_tolerance'] = 0.10
    control['FollowPath'].update(max_vel_x=0.42, max_speed_xy=0.42, trans_stopped_velocity=0.05)
    params['velocity_smoother']['ros__parameters']['max_velocity'][0] = 0.42
    local = params['local_costmap']['local_costmap']['ros__parameters']
    local['inflation_layer']['inflation_radius'] = 0.42
    (directory / 'params.yaml').write_text(yaml.safe_dump(params))
