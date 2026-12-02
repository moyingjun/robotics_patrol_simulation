#!/usr/bin/env python3
"""Read the units and transformed collision extents of the selected COLLADA assets."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODELS = ROOT / 'assets/aws/models'
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def mesh_bounds(path):
    root = ET.parse(path).getroot()
    unit = float(root.find('c:asset/c:unit', NS).get('meter', '1'))
    if root.findtext('c:asset/c:up_axis', namespaces=NS) != 'Z_UP':
        raise ValueError('This scene preparation supports the inspected Z_UP assets only')
    geometry = {}
    for element in root.findall('c:library_geometries/c:geometry', NS):
        mesh = element.find('c:mesh', NS)
        vertex = mesh.find('c:vertices/c:input[@semantic="POSITION"]', NS)
        source = mesh.find("c:source[@id='" + vertex.get('source')[1:] + "']/c:float_array", NS)
        values = np.fromstring(source.text, sep=' ').reshape(-1, 3)
        geometry[element.get('id')] = np.column_stack((values, np.ones(len(values))))
    points = []

    def visit(node, parent):
        matrix = node.find('c:matrix', NS)
        local = np.fromstring(matrix.text, sep=' ').reshape(4, 4) if matrix is not None else np.eye(4)
        combined = parent @ local
        for instance in node.findall('c:instance_geometry', NS):
            points.append((geometry[instance.get('url')[1:]] @ combined.T)[:, :3] * unit)
        for child in node.findall('c:node', NS):
            visit(child, combined)

    for node in root.findall('c:library_visual_scenes/c:visual_scene/c:node', NS):
        visit(node, np.eye(4))
    vertices = np.concatenate(points)
    return {'min': vertices.min(axis=0).tolist(), 'max': vertices.max(axis=0).tolist(),
            'size': np.ptp(vertices, axis=0).tolist(), 'source_unit_m': unit}


def model_bounds(name):
    root = ET.parse(MODELS / name / 'model.sdf').getroot()
    uri = root.findtext('.//collision/geometry/mesh/uri')
    if not uri:
        raise ValueError('No collision mesh: ' + name)
    return mesh_bounds(MODELS / uri.removeprefix('model://'))


if __name__ == '__main__':
    names = ['ShelfD', 'ShelfE', 'ShelfF', 'ClutteringA', 'ClutteringC', 'ClutteringD', 'PalletJackB']
    report = {name: model_bounds('aws_robomaker_warehouse_' + name + '_01') for name in names}
    (ROOT / 'logs').mkdir(exist_ok=True)
    (ROOT / 'logs/asset_dimensions.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
