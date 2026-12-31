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

"""Bake the Fuel actor's skinned poses as static mesh resources for RViz."""

import os
from pathlib import Path
import shutil
from xml.etree import ElementTree as ET

import numpy as np


def _visitor_assets():
    cache = Path(os.environ.get('GZ_FUEL_CACHE_PATH', Path.home() / '.gz/fuel'))
    meshes = cache / 'fuel.gazebosim.org/openrobotics/models/malevisitorphone/1/meshes'
    if not meshes.is_dir():
        raise FileNotFoundError(
            'Download the pedestrian first with gz fuel download -u '
            'https://fuel.gazebosim.org/1.0/OpenRobotics/models/MaleVisitorPhone/1'
        )
    return meshes


def _numbers(node, dtype=float):
    return np.fromstring(node.text, sep=' ', dtype=dtype)


def _skin(root):
    mesh = root.find('.//mesh')
    xyz = _numbers(mesh.find('./source/float_array'))
    points = np.c_[xyz.reshape(-1, 3), np.ones(len(xyz) // 3)]
    skin = root.find('.//skin')
    joints = skin.find('.//Name_array').text.split()
    bind, weights = [_numbers(s) for s in skin.findall('./source/float_array')]
    counts = _numbers(skin.find('vertex_weights/vcount'), int)
    bones, ids = _numbers(skin.find('vertex_weights/v'), int).reshape(-1, 2).T
    blend = np.zeros((len(points), len(joints)))
    blend[np.repeat(np.arange(len(points)), counts), bones] = weights[ids]
    blend /= blend.sum(axis=1)[:, None]
    anim = {
        a.find('channel').get('target').split('/')[0]: _numbers(
            a.findall('source/float_array')[1]
        ).reshape(-1, 4, 4)
        for a in root.findall('.//animation')
        if a.find('channel') is not None
    }
    transforms = {}

    def visit(node, parent):
        matrix = parent @ anim[node.get('id')]
        transforms[node.get('sid')] = matrix
        for child in node.findall("node[@type='JOINT']"):
            visit(child, matrix)

    visit(root.find('.//visual_scene/node'), np.eye(4))
    matrices = np.stack([transforms[j] for j in joints], axis=1) @ bind.reshape(-1, 4, 4)
    return np.einsum('vb,tbij,vj->tvi', blend, matrices, points, optimize=True)[:, :, :3]


def _bake(assets, out, mode):
    tree = ET.parse(assets / f'MaleVisitorPhone{mode.title()}.dae')
    root = tree.getroot()
    root.set('xmlns', root.tag[1:].split('}')[0])
    for node in root.iter():
        node.tag = node.tag.split('}')[-1]
    poses = _skin(root)
    material = root.find('.//instance_controller/bind_material')
    scene = root.find('.//visual_scene')
    for node in list(scene):
        scene.remove(node)
    body = ET.SubElement(scene, 'node', id='visitor')
    geo = ET.SubElement(body, 'instance_geometry', url='#' + root.find('.//geometry').get('id'))
    geo.append(material)
    for node in list(root):
        if node.tag in ('library_controllers', 'library_animations'):
            root.remove(node)
    mesh = root.find('.//mesh')
    poly = mesh.find('polylist')
    data = _numbers(poly.find('p'), int).reshape(-1, 4)
    # Keep positions and UVs. Assimp generates the vertex normals at load time.
    for source in mesh.findall('source'):
        if 'normals' in source.get('id') or 'colors' in source.get('id'):
            mesh.remove(source)
    for input_node in poly.findall('input'):
        if input_node.get('semantic') in ('COLOR', 'NORMAL'):
            poly.remove(input_node)
        if input_node.get('semantic') == 'TEXCOORD':
            input_node.set('offset', '1')
    poly.find('p').text = ' '.join(map(str, data[:, [0, 2]].flat))
    for i, xyz in enumerate(poses[: 27 if mode == 'walk' else 1]):
        mesh.find('source/float_array').text = ' '.join(f'{v:.5f}' for v in xyz.flat)
        tree.write(out / f'{mode}{i}.dae', xml_declaration=True, encoding='utf-8')


def _visitor_meshes(directory):
    assets = _visitor_assets()
    for mode in ('walk', 'idle'):
        _bake(assets, directory, mode)
    shutil.copy(assets / 'MaleVisitorPhone_Diffuse.png', directory)
