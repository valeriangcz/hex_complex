#!/usr/bin/env python3
"""Partition CAD STL components by material and create the colored Xacro/URDF.

Source meshes and the original Xacro/URDF are read-only inputs. Triangles are
partitioned, not cut/remeshed or moved. Classification uses physical component
dimensions and surface locations, not tessellation-dependent triangle counts
or VTK RegionId order.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
from xml.dom import minidom

import numpy as np


RESOURCE_ROOT = Path(__file__).resolve().parents[1]/'resources/hex_magnetic'
XACRO_NS = 'http://www.ros.org/wiki/xacro'
PALETTE = {
    'aluminum': ('colored_aluminum', (.80, .84, .88, 1.)),
    'chassis': ('colored_chassis', (.20, .21, .22, 1.)),
    'motor': ('colored_motor', (.12, .13, .14, 1.)),
    'hardware': ('colored_hardware', (.46, .50, .56, 1.)),
    'handle': ('colored_handle', (.045, .050, .055, 1.)),
    'magnet': ('colored_magnet', (.66, .64, .59, 1.)),
    'switch_red': ('colored_switch_red', (.34, .045, .06, 1.)),
}


def classify_component(stem, center, size):
    """Return the palette group and physical role of a connected CAD component."""
    part = stem.rsplit('_', 1)[-1]
    if stem == 'body':
        # The full-footprint plates are aluminum frames. Smaller inset cover
        # panels and the vertical side panels retain the graphite material.
        if size[0] > .24 and size[1] > .49 and size[2] < .015:
            return 'aluminum', 'chassis_perimeter_frame'
        if (np.allclose(center[:2], [-.045, -.058], atol=1e-5, rtol=0.)
                and np.allclose(size, [.034, .034, .05], atol=1e-5, rtol=0.)):
            return 'switch_red', 'power_switch'
        if ((size[0] > .15 and size[1] > .10 and size[2] < .015)
                or (size[2] > .05 and max(size[:2]) > .10)):
            return 'chassis', 'chassis_panel'
        if center[2] > .04 and size[0] > .10 and size[1] < .03:
            return 'handle', 'carrying_handle'
        axial = 2
    elif part == 'knee':
        if size[2] < .009:
            return 'motor', 'rear_drive_bar'
        return 'aluminum', 'perforated_leg_frame'
    elif part == 'foot':
        if size.max() > .025:
            return 'motor', 'foot_drive_gear'
        return 'aluminum', 'foot_hub'
    elif part == 'suck':
        if max(size[:2]) > .03:
            return 'magnet', 'magnetic_cup'
        return 'hardware', 'spherical_joint_hardware'
    elif part in ('thigh', 'ankle'):
        axial = 1 if part == 'thigh' else 2
        if part == 'ankle' and center[0] > .04 and size[2] > .025:
            return 'motor', 'foot_servo_housing'
    else:
        raise ValueError('Unknown CAD mesh: '+stem)
    radial = np.delete(size, axial)
    if np.allclose(radial, [.057, .057], atol=.0004, rtol=0.) and .045 < size[axial] < .055:
        return 'motor', 'motor_housing'
    if np.allclose(radial, [.053, .053], atol=.0005, rtol=0.) and .04 < size[axial] < .046:
        return 'motor', 'motor_inner_sleeve'
    if np.allclose(radial, [.0375, .0375], atol=.0005, rtol=0.) and .005 < size[axial] < .007:
        return 'motor', 'motor_back_cover'
    if size.max() < .016:
        return 'hardware', 'fastener'
    if stem == 'body':
        if abs(center[0]) < .06 and size[2] > .04 and max(size[:2]) < .05:
            return 'motor', 'deck_sensor_housing'
        return 'aluminum', 'chassis_mount'
    if .04 < abs(center[axial]) < .046 and size.max() < .026:
        return 'motor', 'motor_output_gear'
    if .035 < abs(center[axial]) < .04 and size.max() < .026:
        return 'hardware', 'motor_output_hub'
    return 'aluminum', 'leg_frame_or_flange'


def component_surfaces(material, role, triangles):
    """Split the switch's metal cap/mount from its burgundy cylindrical shell.

    The CAD switch is one connected solid. Its 19 mm shell runs from the deck
    shoulder to the start of the 2 mm rounded metal cap, in both mesh versions.
    Return masks over the original triangles without introducing geometry.
    """
    if role != 'power_switch':
        return [(material, role, np.ones(len(triangles), dtype=bool))]
    top = triangles[:, :, 2].max()
    low = triangles[:, :, 2].min(axis=1)
    high = triangles[:, :, 2].max(axis=1)
    shell = ((low >= top-.021-1e-6) & (high <= top-.002+1e-6)
             & (high-low > 1e-6))
    if not shell.any() or shell.all():
        raise ValueError('Cannot separate the power switch shell and metal cap')
    return [('switch_red', 'switch_shell', shell),
            ('aluminum', 'switch_cap_and_mount', ~shell)]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def partition_mesh(source, output):
    import pyvista as pv
    original = pv.read(source)
    mesh = original.connectivity(extraction_mode='all', label_regions=True)
    faces = mesh.faces.reshape(-1, 4)
    if mesh.n_cells != original.n_cells or not np.all(faces[:, 0] == 3):
        raise ValueError('Expected an unmodified all-triangle STL: '+str(source))
    labels = mesh.cell_data['RegionId']
    groups, components = defaultdict(list), []
    assigned = np.zeros(mesh.n_cells, np.uint8)
    for region in np.unique(labels):
        indices = np.flatnonzero(labels == region)
        points = mesh.points[faces[indices, 1:].ravel()]
        low, high = points.min(axis=0), points.max(axis=0)
        center, size = (low+high)/2, high-low
        material, role = classify_component(source.stem, center, size)
        surfaces = component_surfaces(material, role, mesh.points[faces[indices, 1:]])
        component = dict(role=role, triangles=len(indices), center_m=center.tolist(),
                         size_m=size.tolist())
        if len(surfaces) == 1:
            component['material'] = material
        else:
            component['surfaces'] = []
        for surface_material, surface_role, mask in surfaces:
            surface_indices = indices[mask]
            groups[surface_material].append(surface_indices)
            assigned[surface_indices] += 1
            if len(surfaces) > 1:
                component['surfaces'].append(dict(material=surface_material, role=surface_role,
                                                   triangles=len(surface_indices)))
        components.append(component)
    if not np.all(assigned == 1):
        raise AssertionError('Every source triangle must belong to exactly one material')
    output.mkdir(parents=True, exist_ok=True)
    parts = {}
    for material, batches in sorted(groups.items()):
        indices = np.concatenate(batches)
        triangles = faces[indices, 1:]
        vertices, inverse = np.unique(triangles.ravel(), return_inverse=True)
        compact_faces = np.column_stack((np.full(len(indices), 3), inverse.reshape(-1, 3))).ravel()
        colored = pv.PolyData(mesh.points[vertices], compact_faces)
        destination = output/(material+'.stl')
        colored.save(destination, binary=True)
        reloaded = pv.read(destination)
        if reloaded.n_cells != len(indices):
            raise AssertionError('Triangle count changed during STL export')
        parts[material] = dict(triangles=reloaded.n_cells, bounds=list(reloaded.bounds),
                               area_m2=float(reloaded.area), sha256=sha256(destination))
    combined_bounds = np.array([part['bounds'] for part in parts.values()])
    bounds = np.column_stack((combined_bounds[:, ::2].min(axis=0),
                              combined_bounds[:, 1::2].max(axis=0))).ravel()
    np.testing.assert_array_equal(bounds, original.bounds)
    np.testing.assert_allclose(sum(part['area_m2'] for part in parts.values()), original.area,
                               rtol=1e-10, atol=1e-12)
    return dict(source_sha256=sha256(source), triangles=original.n_cells,
                components=components, parts=parts)


def build_xacro(source, destination, mesh_materials):
    ET.register_namespace('xacro', XACRO_NS)
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(source, parser=parser).getroot()
    for parent in root.iter():
        for child in list(parent):
            if child.tag == '{%s}property' % XACRO_NS and child.get('name') == 'mesh_type':
                parent.remove(child)
    root.insert(0, ET.Element('{%s}arg' % XACRO_NS, name='mesh_type', default='course'))
    root.insert(1, ET.Element('{%s}property' % XACRO_NS, name='mesh_type', value='$(arg mesh_type)'))
    for offset, (name, rgba) in enumerate(PALETTE.values(), 2):
        material = ET.Element('material', name=name)
        ET.SubElement(material, 'color', rgba=' '.join(format(value, '.6g') for value in rgba))
        root.insert(offset, material)
    for link in root.iter('link'):
        for visual in list(link.findall('visual')):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                group = 'magnet' if link.get('name', '').endswith('_toe') else 'hardware'
                for old in visual.findall('material'):
                    visual.remove(old)
                ET.SubElement(visual, 'material', name=PALETTE[group][0])
                continue
            stem = Path(mesh.get('filename')).stem
            offset = list(link).index(visual)
            link.remove(visual)
            for index, group in enumerate(mesh_materials[stem]):
                part = deepcopy(visual)
                part.set('name', stem+'_'+group)
                part.find('geometry/mesh').set(
                    'filename', '../colored_meshes/${mesh_type}/'+stem+'/'+group+'.stl')
                for old in part.findall('material'):
                    part.remove(old)
                ET.SubElement(part, 'material', name=PALETTE[group][0])
                link.insert(offset+index, part)
    for node in root.iter():
        if node.text is not None and not node.text.strip():
            node.text = None
        if node.tail is not None and not node.tail.strip():
            node.tail = None
    document = minidom.parseString(ET.tostring(root, encoding='utf-8'))
    destination.write_bytes(document.toprettyxml(indent='  ', encoding='utf-8'))


def physical_signature(path):
    root = ET.parse(path).getroot()
    for material in root.findall('material'):
        root.remove(material)
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    def canonical(node):
        return node.tag, tuple(sorted(node.attrib.items())), tuple(canonical(child) for child in node)
    return canonical(root)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resources', type=Path, default=RESOURCE_ROOT)
    args = parser.parse_args(argv)
    resources = args.resources.resolve()
    original_xacro = resources/'urdf/hex_all_magnetic.xacro'
    original_urdf = resources/'urdf/hex_all.urdf'
    originals = {path: sha256(path) for path in (original_xacro, original_urdf)}
    colored = resources/'colored_meshes'
    manifest = dict(palette={key: dict(name=name, rgba=rgba) for key, (name, rgba) in PALETTE.items()}, meshes={})
    material_sets = {}
    for mesh_type in ('course', 'fine'):
        for source in sorted((resources/(mesh_type+'_meshes')).glob('*.STL')):
            result = partition_mesh(source, colored/mesh_type/source.stem)
            manifest['meshes'][mesh_type+'/'+source.name] = result
            materials = sorted(result['parts'])
            if source.stem in material_sets and materials != material_sets[source.stem]:
                raise ValueError('Fine/course material groups disagree for '+source.stem)
            material_sets[source.stem] = materials
            print(mesh_type+'/'+source.name, result['triangles'], materials, flush=True)
    xacro_path = resources/'urdf/hex_all_magnetic_colored.xacro'
    urdf_path = resources/'urdf/hex_all_magnetic_colored.urdf'
    build_xacro(original_xacro, xacro_path, material_sets)
    subprocess.run(['xacro', str(xacro_path), '-o', str(urdf_path)], check=True)
    if physical_signature(urdf_path) != physical_signature(original_urdf):
        raise AssertionError('Colored asset changed non-visual URDF elements')
    if any(sha256(path) != digest for path, digest in originals.items()):
        raise AssertionError('Original Xacro or URDF was modified')
    (colored/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n', encoding='utf-8')
    print('Created '+str(xacro_path)+' and '+str(urdf_path), flush=True)


if __name__ == '__main__':
    main()
