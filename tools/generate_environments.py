#!/usr/bin/env python3
"""Regenerate the matching Gazebo, MuJoCo and Nav2 assets for the built-in rooms."""

from pathlib import Path
from xml.etree import ElementTree as ET


SRC = Path(__file__).resolve().parents[1] / 'src'
RESOLUTION = 0.05
WALL = (0.72, 0.74, 0.73)
CABINET = (0.26, 0.43, 0.42)
COUNTER = (0.76, 0.73, 0.64)
APPLIANCE = (0.48, 0.52, 0.55)
PARTITION = (0.37, 0.49, 0.56)
DESK = (0.66, 0.47, 0.33)
RACK = (0.29, 0.36, 0.42)
PALLET = (0.64, 0.45, 0.31)

# Each box is (name, centre x, centre y, width, depth, height, colour).
ROOMS = {
    'kitchen': (7, 5.4, (0.70, 0.64, 0.54), [
        ('north_counter', -0.45, 2.32, 4.7, 0.65, 0.92, CABINET),
        ('west_counter', -3.12, 1.01, 0.65, 3.25, 0.92, CABINET),
        ('refrigerator', 2.78, 2.23, 0.86, 0.82, 1.85, APPLIANCE),
        ('island', 0.48, 0.27, 1.90, 0.95, 0.90, COUNTER),
        ('pantry', 2.98, -1.82, 0.85, 1.12, 1.9, CABINET),
    ]),
    'office': (9, 7.6, (0.42, 0.47, 0.45), [
        ('north_partition', -0.30, 2.52, 0.12, 2.45, 1.38, PARTITION),
        ('east_partition', 2.12, -1.34, 0.12, 1.65, 1.38, PARTITION),
        ('south_partition', 0.72, -2.10, 2.69, 0.12, 1.38, PARTITION),
        ('west_desk', -3.58, 1.87, 1.52, 0.74, 0.76, DESK),
        ('west_chair', -3.50, 0.83, 0.55, 0.55, 0.58, PARTITION),
        ('north_desk', 1.02, 3.23, 1.60, 0.70, 0.76, DESK),
        ('north_chair', 1.02, 2.23, 0.54, 0.54, 0.58, PARTITION),
        ('east_desk', 3.97, 1.21, 0.72, 1.8, 0.76, DESK),
        ('filing_cabinet', 3.87, -2.89, 0.85, 1.20, 1.22, APPLIANCE),
        ('south_desk', -1.80, -3.25, 1.55, 0.71, 0.76, DESK),
    ]),
    'warehouse': (13, 10, (0.56, 0.54, 0.51), [
        (f'rack_{aisle}_{section}', x, y, 0.72, 2.95, 1.65, RACK)
        for aisle, x in enumerate((-4.45, -1.05, 2.1, 4.65), 1)
        for section, y in enumerate((-2.45, 2.45), 1)
    ] + [
        ('loading_pallet_west', -5.61, 0.05, 0.84, 0.95, 0.52, PALLET),
        ('loading_pallet_east', 5.69, 3.50, 0.80, 1.10, 0.68, PALLET),
        ('outbound_crates', 0.76, -4.40, 1.08, 0.88, 0.78, PALLET),
    ]),
}


def numbers(*values):
    return ' '.join(f'{value:.7g}' for value in values)


def child(parent, tag, value, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    element.text = value
    return element


def write_xml(path, root):
    ET.indent(root, space='  ')
    path.write_text(ET.tostring(root, encoding='unicode') + '\n', encoding='utf-8')


def write_gazebo(name, width, depth, colour, boxes):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='default')
    scene = ET.SubElement(world, 'scene')
    child(scene, 'ambient', '0.42 0.40 0.38 1')
    child(scene, 'shadows', 'false')
    physics = ET.SubElement(world, 'physics', name='default_physics', type='ode')
    child(physics, 'max_step_size', '0.001')
    child(physics, 'real_time_factor', '1')
    for system in ('Physics', 'UserCommands', 'SceneBroadcaster', 'Sensors', 'Imu', 'Contact'):
        filename = {'UserCommands': 'user-commands', 'SceneBroadcaster': 'scene-broadcaster'}
        plugin = ET.SubElement(world, 'plugin', name=f'gz::sim::systems::{system}',
                               filename=f'gz-sim-{filename.get(system, system.lower())}-system')
        if system == 'Sensors':
            child(plugin, 'render_engine', 'ogre2')
    light = ET.SubElement(world, 'light', name='room_light', type='directional')
    child(light, 'direction', '0.2 0.1 -1')
    child(light, 'diffuse', '0.65 0.65 0.62 1')
    child(light, 'cast_shadows', 'false')
    gui = ET.SubElement(world, 'gui')
    camera = ET.SubElement(gui, 'camera', name='user_camera')
    child(camera, 'pose', numbers(0, 0, 1.6 * max(width, depth), 0, 1.55, 0))

    floor = ('floor', 0, 0, width + 1, depth + 1, 0.10, colour)
    for label, x, y, sx, sy, sz, rgba in [floor, *boxes]:
        model = ET.SubElement(world, 'model', name=label)
        child(model, 'static', 'true')
        z = -sz / 2 if label == 'floor' else sz / 2
        child(model, 'pose', numbers(x, y, z, 0, 0, 0))
        link = ET.SubElement(model, 'link', name='body')
        for kind in ('collision', 'visual'):
            part = ET.SubElement(link, kind, name=kind)
            geometry = ET.SubElement(part, 'geometry')
            child(ET.SubElement(geometry, 'box'), 'size', numbers(sx, sy, sz))
            if kind == 'visual':
                material = ET.SubElement(part, 'material')
                child(material, 'ambient', numbers(*rgba, 1))
                child(material, 'diffuse', numbers(*rgba, 1))
    write_xml(SRC / 'vacuum_gazebo' / 'worlds' / f'{name}.world', sdf)


def write_mujoco(name, width, depth, colour, boxes):
    mjcf = ET.Element('mujoco', model=f'RoboVAC {name}')
    world = ET.SubElement(mjcf, 'worldbody')
    ET.SubElement(world, 'light', name='room_light', pos='0 0 8', dir='0.2 0.1 -1',
                  directional='true', ambient='.42 .40 .38', diffuse='.65 .65 .62')
    ET.SubElement(world, 'geom', name='floor', type='plane',
                  size=numbers(width / 2 + 0.5, depth / 2 + 0.5, 0.1),
                  rgba=numbers(*colour, 1))
    for label, x, y, sx, sy, sz, rgba in boxes:
        ET.SubElement(world, 'geom', name=label, type='box', pos=numbers(x, y, sz / 2),
                      size=numbers(sx / 2, sy / 2, sz / 2), rgba=numbers(*rgba, 1))
    write_xml(SRC / 'vacuum_mujoco' / 'mjcf' / f'{name}.xml', mjcf)


def write_map(name, width, depth, boxes):
    margin = 0.4
    origin_x, origin_y = -width / 2 - margin, -depth / 2 - margin
    cols = round((width + 2 * margin) / RESOLUTION)
    rows = round((depth + 2 * margin) / RESOLUTION)
    rectangles = [(x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2)
                  for _, x, y, sx, sy, _, _ in boxes]
    pixels = bytearray()
    for row in reversed(range(rows)):
        y = origin_y + (row + 0.5) * RESOLUTION
        for col in range(cols):
            x = origin_x + (col + 0.5) * RESOLUTION
            if any(left <= x <= right and bottom <= y <= top
                   for left, right, bottom, top in rectangles):
                pixels.append(0)
            elif abs(x) < width / 2 and abs(y) < depth / 2:
                pixels.append(254)
            else:
                pixels.append(205)
    folder = SRC / 'vacuum_gazebo' / 'maps'
    (folder / f'{name}.pgm').write_bytes(f'P5\n{cols} {rows}\n255\n'.encode() + pixels)
    (folder / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{origin_x:.2f}, {origin_y:.2f}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n', encoding='utf-8')


def main():
    for name, (width, depth, colour, furniture) in ROOMS.items():
        walls = [
            ('wall_west', -width / 2, 0, 0.12, depth + 0.12, 2, WALL),
            ('wall_east', width / 2, 0, 0.12, depth + 0.12, 2, WALL),
            ('wall_south', 0, -depth / 2, width, 0.12, 2, WALL),
            ('wall_north', 0, depth / 2, width, 0.12, 2, WALL),
        ]
        boxes = walls + furniture
        write_gazebo(name, width, depth, colour, boxes)
        write_mujoco(name, width, depth, colour, boxes)
        write_map(name, width, depth, boxes)


if __name__ == '__main__':
    main()
