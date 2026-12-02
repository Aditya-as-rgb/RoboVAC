#!/usr/bin/env python3
"""Regenerate the matching Gazebo, MuJoCo and Nav2 assets for the built-in rooms."""

from dataclasses import dataclass
from math import cos, pi, sin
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
CHARCOAL = (0.15, 0.18, 0.19)
STEEL = (0.59, 0.62, 0.63)
STONE = (0.84, 0.82, 0.76)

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


@dataclass(frozen=True)
class Visual:
    name: str
    pos: tuple
    size: tuple
    colour: tuple
    kind: str = 'box'
    yaw: float = 0


class Furniture:
    """Parts in metres, with the front at negative local Y and Z measured from the floor."""

    def __init__(self, label, width, depth, height, colour, yaw=0):
        self.label = label
        self.width, self.depth = (depth, width) if abs(yaw) == pi / 2 else (width, depth)
        self.height = height
        self.colour = colour
        self.yaw = yaw
        self.parts = []

    def add(self, name, pos, size, colour, kind='box', yaw=0):
        x, y, z = pos
        c, s = cos(self.yaw), sin(self.yaw)
        self.parts.append(Visual(
            name, (c * x - s * y, s * x + c * y, z), size, colour, kind, self.yaw + yaw))

    def box(self, name, x, y, z, width, depth, height, colour, yaw=0):
        self.add(name, (x, y, z), (width, depth, height), colour, yaw=yaw)

    def cylinder(self, name, x, y, z, radius, length, colour):
        self.add(name, (x, y, z), (radius, length), colour, 'cylinder')


def cabinets(furniture):
    f = furniture
    w, d, h = f.width, f.depth, f.height
    tall = f.label == 'pantry'
    island = f.label == 'island'
    colour = (0.30, 0.43, 0.38) if island else f.colour
    kick, top = 0.10, 0.045
    body_height = h - kick - top
    f.box('recessed_toe_kick', 0, 0.025, kick / 2, w - .06, d - .12, kick, CHARCOAL)
    f.box('cabinet_cases', 0, .013, kick + body_height / 2, w - .035, d - .06,
          body_height, tuple(c * .72 for c in colour))
    count = round(w / .61)
    for i in range(count):
        x = ((i + .5) / count - .5) * (w - .04)
        f.box(f'door_{i}', x, -d / 2 + .033, kick + body_height / 2,
              (w - .04) / count - .012, .022, body_height - .014, colour)
        f.box(f'pull_{i}', x + (.12 if tall else 0), -d / 2 + .013,
              1.12 if tall else h - .14, .018 if tall else .14, .018,
              .22 if tall else .016, STEEL)

    z = h - top / 2
    if f.label == 'north_counter':
        # Four slabs leave an opening for the sink bowl.
        sink_x, sink_w, sink_d = -.72, .57, .38
        left = sink_x - sink_w / 2
        right = sink_x + sink_w / 2
        f.box('worktop_left', (left - w / 2) / 2, 0, z, left + w / 2, d, top, STONE)
        f.box('worktop_right', (right + w / 2) / 2, 0, z, w / 2 - right, d, top, STONE)
        for side in (-1, 1):
            f.box(f'worktop_bridge_{side}', sink_x, side * (d + sink_d) / 4, z,
                  sink_w, (d - sink_d) / 2, top, STONE)
            f.box(f'sink_rim_front_back_{side}', sink_x, side * sink_d / 2, h + .002,
                  sink_w + .035, .018, .008, STEEL)
            f.box(f'sink_rim_side_{side}', sink_x + side * sink_w / 2, 0, h + .002,
                  .018, sink_d, .008, STEEL)
        # The visible bowl sits in the countertop recess.
        f.box('sink_basin', sink_x, 0, h - .041, sink_w, sink_d, .008, (.37, .42, .44))
        f.cylinder('drain', sink_x + .13, .07, h - .035, .024, .006, CHARCOAL)
        f.cylinder('faucet_base', sink_x, .249, h + .065, .016, .13, STEEL)
        f.box('faucet_spout', sink_x, .178, h + .13, .028, .166, .025, STEEL)
        f.cylinder('faucet_nozzle', sink_x, .106, h + .113, .014, .04, STEEL)
        f.box('cutting_board', .32, -.01, h + .012, .39, .24, .024, DESK, .1)
    else:
        f.box('worktop' if not tall else 'top_trim', 0, 0, z, w, d, top,
              colour if tall else STONE)
    if f.label == 'west_counter':
        f.box('ceramic_cooktop', 0, .02, h + .009, .62, .49, .018, CHARCOAL)
        for i, (x, y) in enumerate(((-.15, -.09), (.15, -.09), (-.15, .14), (.15, .14))):
            f.cylinder(f'burner_ring_{i}', x, y, h + .019, .086, .004, (.32, .34, .35))
            f.cylinder(f'burner_glass_{i}', x, y, h + .022, .080, .004, CHARCOAL)
    if island:
        f.cylinder('bowl_base', .51, .08, h + .019, .095, .038, (.35, .41, .45))
        f.cylinder('bowl_rim', .51, .08, h + .049, .143, .024, (.52, .57, .59))
        f.cylinder('bowl_interior', .51, .08, h + .061, .128, .006, (.26, .31, .34))


def refrigerator(f):
    w, d, h = f.width, f.depth, f.height
    f.box('case', 0, .038, h / 2, w, d - .076, h, (.39, .43, .45))
    f.box('plinth', 0, -d / 2 + .04, .035, w - .05, .08, .07, CHARCOAL)
    f.box('freezer_drawer', 0, -d / 2 + .041, .338, w - .016, .068, .52, STEEL)
    f.box('freezer_pull', 0, -d / 2 + .006, .53, w * .65, .018, .023, CHARCOAL)
    for side in (-1, 1):
        f.box(f'upper_door_{side}', side * w / 4, -d / 2 + .041, 1.225,
              w / 2 - .012, .068, 1.23, STEEL)
        f.box(f'upper_pull_{side}', side * .072, -d / 2 + .004, 1.11,
              .022, .024, .35, CHARCOAL)
    f.box('control_panel', w / 4, -d / 2 + .006, 1.46, .09, .006, .067, CHARCOAL)


def desk(f):
    w, d, h = f.width, f.depth, f.height
    f.box('work_surface', 0, 0, h - .019, w, d, .038, f.colour)
    for side in (-1, 1):
        for end in (-1, 1):
            f.box(f'leg_{side}_{end}', side * (w / 2 - .079), end * (d / 2 - .083),
                  (h - .038) / 2, .044, .044, h - .038, CHARCOAL)
        f.box(f'side_rail_{side}', side * (w / 2 - .079), 0, h - .065,
              .044, d - .12, .036, CHARCOAL)
    f.box('monitor_foot', .08, .09, h + .009, .22, .16, .018, CHARCOAL)
    f.box('monitor_stand', .08, .132, h + .12, .045, .03, .22, CHARCOAL)
    f.box('monitor_frame', .08, .118, h + .26, .52, .044, .30, CHARCOAL)
    f.box('monitor_display', .08, .095, h + .27, .486, .004, .266, (.21, .27, .30))
    f.box('keyboard', .06, -.12, h + .010, .39, .135, .020, (.25, .26, .26))
    f.box('notebook', -.48, -.05, h + .011, .19, .23, .022, (.55, .64, .65), .12)
    f.cylinder('desk_cup', .54, .16, h + .046, .036, .092, (.65, .68, .63))


def chair(f):
    seat, frame = (.26, .36, .39), CHARCOAL
    f.cylinder('gas_lift', 0, 0, .225, .025, .35, STEEL)
    for i in range(5):
        yaw = i * 2 * pi / 5
        x, y = cos(yaw), sin(yaw)
        f.box(f'base_spoke_{i}', .107 * x, .107 * y, .075, .22, .032, .033, frame, yaw)
        f.cylinder(f'caster_{i}', .22 * x, .22 * y, .029, .027, .058, frame)
    f.box('seat_shell', 0, 0, .408, .44, .42, .045, frame)
    f.box('seat_cushion', 0, -.014, .45, .42, .40, .060, seat)
    f.box('back_support', 0, .193, .56, .060, .044, .31, frame)
    f.box('backrest_frame', 0, .206, .71, .414, .055, .36, frame)
    f.box('backrest_pad', 0, .168, .71, .380, .046, .325, seat)
    for side in (-1, 1):
        f.box(f'arm_support_{side}', side * .237, .09, .518, .026, .028, .17, frame)
        f.box(f'armrest_{side}', side * .237, .013, .611, .047, .22, .033, frame)


def office_storage(f):
    w, d, h = f.width, f.depth, f.height
    if 'partition' in f.label:
        f.box('fabric_panel', 0, 0, (h + .08) / 2, w - .06, d - .025, h - .08, f.colour)
        for side in (-1, 1):
            f.box(f'upright_{side}', side * (w / 2 - .021), 0, h / 2, .042, d, h, CHARCOAL)
        f.box('top_rail', 0, 0, h - .022, w, d, .044, STEEL)
        f.box('base_channel', 0, 0, .045, w, d, .09, CHARCOAL)
        return
    f.box('steel_case', 0, .018, h / 2, w, d - .036, h, f.colour)
    for i in range(4):
        z = .17 + i * .292
        f.box(f'drawer_{i}', 0, -d / 2 + .022, z, w - .048, .025, .28, STEEL)
        f.box(f'drawer_pull_{i}', 0, -d / 2 + .007, z + .036, .16, .018, .029, CHARCOAL)
        f.box(f'label_holder_{i}', .24, -d / 2 + .007, z + .045, .07, .008, .038, STONE)


def carton(f, name, x, y, bottom, width, depth, height, colour):
    top = bottom + height
    f.box(name, x, y, bottom + height / 2, width, depth, height, colour)
    f.box(f'{name}_tape', x, y, top + .0015, .043, depth, .003, (.72, .62, .45))
    f.box(f'{name}_label', x + width * .22, y - depth * .21, top + .0015,
          .095, .072, .003, (.78, .78, .71))


def rack(f):
    w, d, h = f.width, f.depth, f.height
    beam = (.66, .35, .16)
    for x, post in ((-w / 2 + .034, 'left'), (0, 'middle'), (w / 2 - .034, 'right')):
        for side in (-1, 1):
            f.box(f'{post}_upright_{side}', x, side * (d / 2 - .033), h / 2,
                  .068, .066, h, f.colour)
    for i, z in enumerate((.20, .71, 1.22)):
        for side in (-1, 1):
            f.box(f'beam_{i}_{side}', 0, side * (d / 2 - .039), z,
                  w, .076, .075, beam)
        f.box(f'shelf_{i}', 0, 0, z + .046, w - .08, d - .13, .025, (.48, .45, .40))
    # Vary the stock between bays and leave some shelves open.
    aisle, section = map(int, f.label.split('_')[-2:])
    for i, z in enumerate((.259, .769, 1.279)):
        for j, x in enumerate((-.95, -.39, .43, .98)):
            if (aisle + 2 * section + 3 * i + j) % 7 < 2:
                continue
            shade = (aisle + section + i + j) % 3
            carton(f, f'carton_{i}_{j}', x, (-1) ** j * .079, z,
                   (.34, .45, .40)[shade], .40, (.25, .34, .29)[shade],
                   ((.61, .48, .33), (.70, .57, .41), (.53, .43, .31))[shade])


def pallet(f):
    w, d, h = f.width, f.depth, f.height
    for i in range(3):
        f.box(f'stringer_{i}', (i - 1) * w * .42, 0, .051, .11, d, .102, (.46, .33, .22))
    for i in range(5):
        f.box(f'deck_board_{i}', 0, (i - 2) * d / 5, .121, w, d * .16, .038, f.colour)
    for i, side in enumerate((-1, 1)):
        carton(f, f'load_{i}', side * w * .24, -.03, .14,
               w * .445, d * .82, h - (.20 if i else .14),
               (.64, .51, .36) if i else (.56, .43, .29))


def furniture_parts(label, width, depth, height, colour):
    if label in {'floor', 'wall_north', 'wall_south', 'wall_east', 'wall_west'}:
        return []
    rotation = {
        'west_counter': pi / 2, 'pantry': -pi / 2,
        'east_desk': -pi / 2, 'south_desk': pi, 'filing_cabinet': -pi / 2,
        'north_partition': pi / 2, 'east_partition': pi / 2,
        'west_chair': pi, 'north_chair': pi,
    }
    yaw = pi / 2 if label.startswith('rack_') else rotation.get(label, 0)
    f = Furniture(label, width, depth, height, colour, yaw=yaw)
    if label.endswith('_counter') or label in {'island', 'pantry'}:
        cabinets(f)
    elif label == 'refrigerator':
        refrigerator(f)
    elif label.endswith('_desk'):
        desk(f)
    elif label.endswith('_chair'):
        chair(f)
    elif label.startswith('rack_'):
        rack(f)
    elif label.startswith('loading_pallet_') or label == 'outbound_crates':
        pallet(f)
    else:
        office_storage(f)
    return f.parts


def floor_details(name, width, depth):
    if name == 'warehouse':
        paint = (.69, .61, .40)
        for i, x in enumerate((-5.04, -3.87, -1.63, -.47, 1.52, 2.68, 4.07, 5.23)):
            for side in (-1, 1):
                yield Visual(f'aisle_stripe_{i}_{side}', (x, side * 2.68, .002),
                             (.038, 2.72, .001), paint)
        for side in (-1, 1):
            yield Visual(f'cross_aisle_stripe_{side}', (0, side * 1.03, .002),
                         (12.4, .048, .001), paint)
        return
    spacing = .60 if name == 'kitchen' else .50
    seam = (.64, .58, .50) if name == 'kitchen' else (.396, .445, .429)
    for i in range(-int(width / (2 * spacing)), int(width / (2 * spacing)) + 1):
        yield Visual(f'floor_seam_x_{i}', (i * spacing, 0, .002), (.009, depth, .001), seam)
    for i in range(-int(depth / (2 * spacing)), int(depth / (2 * spacing)) + 1):
        yield Visual(f'floor_seam_y_{i}', (0, i * spacing, .002), (width, .009, .001), seam)


def numbers(*values):
    return ' '.join(f'{value:.7g}' for value in values)


def child(parent, tag, value, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    element.text = value
    return element


def write_xml(path, root):
    ET.indent(root, space='  ')
    path.write_text(ET.tostring(root, encoding='unicode') + '\n', encoding='utf-8')


def write_sdf_visual(link, part, z_offset=0):
    node = ET.SubElement(link, 'visual', name=part.name)
    x, y, z = part.pos
    child(node, 'pose', numbers(x, y, z + z_offset, 0, 0, part.yaw))
    geometry = ET.SubElement(node, 'geometry')
    if part.kind == 'cylinder':
        cylinder = ET.SubElement(geometry, 'cylinder')
        child(cylinder, 'radius', numbers(part.size[0]))
        child(cylinder, 'length', numbers(part.size[1]))
    else:
        child(ET.SubElement(geometry, 'box'), 'size', numbers(*part.size))
    material = ET.SubElement(node, 'material')
    child(material, 'ambient', numbers(*part.colour, 1))
    child(material, 'diffuse', numbers(*part.colour, 1))
    child(material, 'specular', '0.12 0.12 0.12 1')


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
    for label, x, y, sx, sy, sz, colour in [floor, *boxes]:
        model = ET.SubElement(world, 'model', name=label)
        child(model, 'static', 'true')
        z = -sz / 2 if label == 'floor' else sz / 2
        child(model, 'pose', numbers(x, y, z, 0, 0, 0))
        link = ET.SubElement(model, 'link', name='body')
        collision = ET.SubElement(link, 'collision', name='collision')
        geometry = ET.SubElement(collision, 'geometry')
        child(ET.SubElement(geometry, 'box'), 'size', numbers(sx, sy, sz))
        parts = furniture_parts(label, sx, sy, sz, colour)
        if parts:
            for part in parts:
                write_sdf_visual(link, part, z_offset=-z)
        else:
            write_sdf_visual(link, Visual('visual', (0, 0, 0), (sx, sy, sz), colour))
        if label == 'floor':
            for part in floor_details(name, width, depth):
                write_sdf_visual(link, part, z_offset=-z)
    write_xml(SRC / 'vacuum_gazebo' / 'worlds' / f'{name}.world', sdf)


def write_mjcf_visual(body, part, prefix):
    if part.kind == 'cylinder':
        size = (part.size[0], part.size[1] / 2)
    else:
        size = tuple(side / 2 for side in part.size)
    ET.SubElement(body, 'geom', name=f'{prefix}_{part.name}', type=part.kind,
                  pos=numbers(*part.pos), size=numbers(*size),
                  quat=numbers(cos(part.yaw / 2), 0, 0, sin(part.yaw / 2)),
                  rgba=numbers(*part.colour, 1), group='2', contype='0', conaffinity='0')


def write_mujoco(name, width, depth, colour, boxes):
    mjcf = ET.Element('mujoco', model=f'RoboVAC {name}')
    world = ET.SubElement(mjcf, 'worldbody')
    ET.SubElement(world, 'light', name='room_light', pos='0 0 8', dir='0.2 0.1 -1',
                  directional='true', ambient='.34 .32 .30', diffuse='.49 .49 .47',
                  specular='.08 .08 .08')
    ET.SubElement(world, 'geom', name='floor', type='plane',
                  size=numbers(width / 2 + 0.5, depth / 2 + 0.5, 0.1),
                  rgba=numbers(*colour, 1))
    floor_visuals = ET.SubElement(world, 'body', name='floor_visuals')
    for part in floor_details(name, width, depth):
        write_mjcf_visual(floor_visuals, part, 'floor')
    for label, x, y, sx, sy, sz, colour in boxes:
        parts = furniture_parts(label, sx, sy, sz, colour)
        # MuJoCo's default viewer hides group 3. The lidar still uses these collision boxes.
        ET.SubElement(world, 'geom', name=label, type='box', pos=numbers(x, y, sz / 2),
                      size=numbers(sx / 2, sy / 2, sz / 2), rgba=numbers(*colour, 1),
                      group='3' if parts else '0')
        if parts:
            body = ET.SubElement(world, 'body', name=f'{label}_visuals', pos=numbers(x, y, 0))
            for part in parts:
                write_mjcf_visual(body, part, label)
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
        # A gray value of 205 encodes about 19.61% occupancy and must remain unknown.
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='utf-8')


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
