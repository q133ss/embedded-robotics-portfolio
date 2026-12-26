#!/usr/bin/env python3
"""Build a self-contained SDF world with separate architectural and navigation geometry."""
from argparse import ArgumentParser
import math
from pathlib import Path
import xml.etree.ElementTree as ET


PALETTE = {
    'floor': '.68 .70 .69', 'floor_light': '.77 .79 .77', 'joint': '.43 .46 .45',
    'wall': '.86 .87 .84', 'white': '.91 .92 .89', 'steel': '.31 .37 .40',
    'trim': '.10 .14 .16', 'rubber': '.055 .063 .067', 'glass': '.45 .69 .75',
    'slate': '.20 .27 .30', 'teal': '.03 .48 .47', 'teal_dark': '.035 .26 .28',
    'lime': '.74 .84 .18', 'orange': '.92 .45 .15', 'wood': '.60 .40 .25',
    'kraft': '.67 .49 .31', 'kraft_light': '.80 .65 .45', 'tape': '.49 .32 .20',
    'screen': '.035 .13 .17', 'blue': '.29 .51 .65', 'leaf': '.18 .41 .29',
    'light': '.92 .96 1.0',
}
SPAWN = (0.0, -5.0, math.pi / 2)


def add(parent, tag, content=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if content is not None:
        node.text = str(content)
    return node


def vector(values):
    return ' '.join(f'{value:.5g}' for value in values)


def geometry(node, dimensions):
    if len(dimensions) == 3:
        add(add(add(node, 'geometry'), 'box'), 'size', vector(dimensions))
    else:
        cylinder = add(add(node, 'geometry'), 'cylinder')
        add(cylinder, 'radius', dimensions[0])
        add(cylinder, 'length', dimensions[1])


class Scene:
    def __init__(self, world):
        self.world = world
        self.model = None

    def group(self, name):
        self.model = add(self.world, 'model', name=name)
        add(self.model, 'static', 'true')

    def solid(self, name, xyz, dimensions, color, *, collision=True, yaw=0,
              opacity=1, glow=False, shadow=True):
        link = add(self.model, 'link', name=name)
        add(link, 'pose', vector((*xyz, 0, 0, yaw)))
        if collision:
            geometry(add(link, 'collision', name='collision'), dimensions)
        visual = add(link, 'visual', name='visual')
        geometry(visual, dimensions)
        add(visual, 'cast_shadows', str(shadow).lower())
        if opacity < 1:
            add(visual, 'transparency', 1 - opacity)
        material = add(visual, 'material')
        rgba = f'{PALETTE[color]} 1'
        add(material, 'ambient', rgba)
        add(material, 'diffuse', rgba)
        add(material, 'specular', '0.12 0.13 0.14 1')
        if glow:
            add(material, 'emissive', rgba)

    def stripe(self, name, x, y, width, length, color='lime', yaw=0, z=0.005):
        self.solid(name, (x, y, z), (width, length, .004), color, collision=False,
                   yaw=yaw, shadow=False)

    def wall(self, name, x, y, width, parallel_y, glass=False):
        def panel(key, z, thickness, height, color, **options):
            size = (thickness, width, height) if parallel_y else (width, thickness, height)
            self.solid(f'{name}_{key}', (x, y, z), size, color, **options)

        if glass:
            panel('lower_infill', .21, .14, .42, 'teal_dark')
            panel('glazing', 1.40, .045, 1.98, 'glass', opacity=.25, shadow=False)
            panel('sill', .44, .17, .044, 'trim')
            panel('top_rail', 2.40, .18, .10, 'trim')
            panel('privacy_band', 1.22, .052, .08, 'white', collision=False,
                  opacity=.63, shadow=False)
            count = max(2, math.ceil(width / 1.35) + 1)
            for index in range(count):
                offset = (index / (count - 1) - .5) * (width - .07)
                px, py = (x, y + offset) if parallel_y else (x + offset, y)
                self.solid(f'{name}_mullion_{index}', (px, py, 1.40), (.10, .10, 2.03), 'trim')
        else:
            panel('partition', 1.20, .17, 2.40, 'wall')
            panel('baseboard', .055, .185, .11, 'trim', collision=False)
            panel('header', 2.35, .186, .10, 'steel', collision=False)

    def portal(self, name, x, y, opening):
        for side in (-1, 1):
            self.solid(f'{name}_{side}', (x, y + side * (opening / 2 + .046), 1.19),
                       (.30, .092, 2.38), 'trim')
        self.solid(f'{name}_lintel', (x, y, 2.32), (.31, opening + .184, .24), 'trim')
        self.solid(f'{name}_lamp', (x, y, 2.193), (.23, opening - .10, .018), 'teal',
                   collision=False, glow=True)
        for side in (-1, 1):
            self.stripe(f'{name}_threshold_{side}', x + side * .24, y, .045,
                        opening - .13, 'teal')

    def rack(self, name, x, y):
        self.group(name)
        for dx in (-.43, .43):
            for dy in (-.99, .99):
                self.solid(f'post_{dx}_{dy}', (x + dx, y + dy, .95), (.069, .069, 1.9), 'slate')
                self.solid(f'foot_{dx}_{dy}', (x + dx, y + dy, .055), (.145, .14, .11), 'orange')
        for level, height in enumerate((.39, .90, 1.42)):
            self.solid(f'shelf_{level}', (x, y, height), (.89, 2.08, .045), 'steel')
            self.solid(f'beam_{level}', (x + .45, y, height - .04), (.06, 2.10, .085), 'orange')
            for index, dy in enumerate((-.66, -.03, .61)):
                if (level + index) % 4 == 2:
                    continue
                carton_y = y + dy
                carton_x = x + (.05 if index % 2 else -.10)
                carton_size = .29 if (index + level) % 2 else .38
                bottom = height + .025
                self.solid(f'carton_{level}_{index}', (carton_x, carton_y, bottom + carton_size / 2),
                           (.61, .47, carton_size), 'kraft' if index % 2 else 'kraft_light')
                self.solid(f'tape_{level}_{index}', (carton_x, carton_y, bottom + carton_size + .002),
                           (.61, .064, .005), 'tape', collision=False)
                self.solid(f'label_{level}_{index}', (carton_x + .307, carton_y - .08, bottom + .12),
                           (.006, .13, .058), 'white', collision=False)

    def bench(self, name, x, y):
        self.group(name)
        for dx in (-.48, .48):
            for dy in (-.39, .39):
                self.solid(f'leg_{dx}_{dy}', (x + dx, y + dy, .43), (.078, .078, .86), 'slate')
        self.solid('base_cabinet', (x - .35, y, .35), (.36, .76, .68), 'teal_dark')
        self.solid('worktop', (x, y, .88), (1.14, 1.02, .08), 'white')
        self.solid('backboard', (x - .49, y, 1.18), (.056, .96, .53), 'steel')
        self.solid('monitor_base', (x - .18, y + .02, .95), (.29, .35, .051), 'trim')
        self.solid('monitor_stem', (x - .24, y + .02, 1.09), (.052, .056, .28), 'trim')
        self.solid('monitor', (x - .27, y + .02, 1.27), (.066, .49, .31), 'trim')
        self.solid('monitor_glass', (x - .231, y + .02, 1.27), (.008, .425, .251), 'screen')
        for line in range(4):
            self.solid(f'interface_{line}', (x - .225, y - .005, 1.34 - .044 * line),
                       (.004, .29 - .035 * line, .012), 'teal' if line % 2 else 'blue',
                       collision=False, glow=True)
        self.solid('keyboard', (x + .20, y + .028, .925), (.16, .34, .028), 'trim')
        self.solid('parts_bin', (x + .22, y - .33, .987), (.203, .20, .144), 'orange')
        self.solid('work_mat', (x + .19, y + .29, .925), (.31, .19, .013), 'teal', collision=False)

    def planter(self, name, x, y):
        self.group(name)
        self.solid('pot', (x, y, .23), (.26, .46), 'slate')
        self.solid('soil', (x, y, .468), (.226, .016), 'tape', collision=False)
        for index in range(9):
            angle = index * math.tau / 9
            dx, dy = .14 * math.cos(angle), .14 * math.sin(angle)
            self.solid(f'foliage_{index}', (x + dx, y + dy, .66 + .11 * (index % 3)),
                       (.27, .105, .064), 'leaf', yaw=angle, collision=False)

    def fixture(self, name, x, y, length):
        self.solid(f'{name}_housing', (x, y, 2.81), (length, .17, .083), 'trim',
                   collision=False)
        self.solid(f'{name}_diffuser', (x, y, 2.756), (length - .08, .116, .025), 'light',
                   collision=False, glow=True, shadow=False)

def layout(scene):
    scene.group('foundation')
    scene.solid('floor', (0, 0, -.10), (20.36, 14.36, .20), 'floor')
    for index in range(1, 10):
        scene.stripe(f'joint_x_{index}', index * 2 - 10, 0, .012, 14, 'joint')
    for index in range(1, 7):
        scene.stripe(f'joint_y_{index}', 0, index * 2 - 7, 20, .012, 'joint')
    for index, x in enumerate((-2.62, 2.62)):
        scene.stripe(f'aisle_edge_{index}', x, 0, .045, 12.6, 'teal', z=.008)
        for dash in range(7):
            scene.stripe(f'aisle_dash_{index}_{dash}', x * .87, -5.8 + dash * 1.8,
                         .065, .60, 'white', z=.008)

    scene.group('architecture')
    scene.wall('north', 0, 7, 20.25, False)
    scene.wall('south', 0, -7, 20.25, False)
    scene.wall('east', 10, 0, 14.1, True, glass=True)
    scene.wall('west', -10, 0, 14.1, True)
    for name, x, door_a, door_b in (('store', -3.2, 1.75, 1.75),
                                     ('lab', 3.2, 1.75, 1.14)):
        start = -7.0
        for index, (y, opening) in enumerate(((-3.2, door_a), (3.15, door_b))):
            end = y - opening / 2 - .07
            scene.wall(f'{name}_{index}', x, (start + end) / 2, end - start, True,
                       glass=name == 'lab')
            scene.portal(f'{name}_door_{index}', x, y, opening)
            start = y + opening / 2 + .07
        scene.wall(f'{name}_north', x, (start + 7) / 2, 7 - start, True, glass=name == 'lab')
    # A short extension makes the narrow doorway a corridor through the lab partition.
    for index, offset in enumerate((-1, 1)):
        scene.wall(f'narrow_return_{index}', 4.12, 3.15 + offset * .658, 1.70, False, glass=True)

    scene.group('roof_services')
    for index, y in enumerate((-5.2, -1.7, 1.7, 5.2)):
        scene.solid(f'truss_{index}', (0, y, 3.00), (20.1, .12, .16), 'steel', collision=False)
        for lane, x in enumerate((-6.7, -.1, 6.7)):
            scene.fixture(f'line_{index}_{lane}', x, y, 3.70)
    for y in (-6.2, 6.2):
        for index, x in enumerate((-9.72, 9.72)):
            scene.solid(f'column_{index}_{y}', (x, y, 1.47), (.32, .32, 2.94), 'slate')

    for index, (x, y) in enumerate(((-8.7, -4.65), (-8.7, -1.82), (-8.7, 1.15),
                                    (-8.7, 4.37), (-5.85, .05), (-5.85, 4.70))):
        scene.rack(f'storage_rack_{index}', x, y)
    for index, (x, y) in enumerate(((8.85, -4.68), (8.85, -2.72), (8.85, -.75),
                                    (8.85, 1.24), (8.85, 3.32), (8.85, 5.45),
                                    (5.5, -.60), (5.5, 5.45))):
        scene.bench(f'workstation_{index}', x, y)
    for index, (x, y) in enumerate(((-2.39, 5.85), (2.37, 5.95),
                                    (-2.39, -5.82), (7.95, 6.40))):
        scene.planter(f'planter_{index}', x, y)

    scene.group('pallet_staging')
    for index, (x, y) in enumerate(((-6.18, -5.58), (-7.35, 6.01))):
        for slat in range(5):
            scene.solid(f'deck_{index}_{slat}', (x, y + (slat - 2) * .17, .105),
                        (1.04, .135, .055), 'wood')
        for block in range(3):
            scene.solid(f'runner_{index}_{block}', (x + (block - 1) * .36, y, .04),
                        (.11, .83, .079), 'tape')
            scene.solid(f'case_{index}_{block}', (x + (block - 1) * .32, y, .35),
                        (.29, .68, .47), 'kraft_light' if block % 2 else 'kraft')
    for index, y in enumerate((-6.50, -4.91)):
        scene.stripe(f'bay_{index}', -6.8, y, 2.50, .050, 'orange', z=.008)

    scene.group('docking_bay')
    scene.solid('pedestal', (0, -6.77, .31), (1.02, .36, .62), 'teal_dark')
    scene.solid('shell', (0, -6.82, .57), (.84, .24, .45), 'slate')
    scene.solid('status_panel', (0, -6.692, .65), (.50, .024, .17), 'screen',
                collision=False)
    scene.solid('status_line', (0, -6.674, .65), (.34, .014, .022), 'lime',
                collision=False, glow=True)
    for side in (-1, 1):
        scene.solid(f'guide_{side}', (side * .52, -6.45, .092), (.080, .34, .184), 'steel')
        scene.stripe(f'bay_line_{side}', side * .61, -6.01, .068, 1.32, 'lime', z=.008)
        for index in range(4):
            scene.stripe(f'warning_{side}_{index}', side * .61, -5.38 + index * .15,
                         .07, .19, 'trim', yaw=side * .62, z=.012)
    scene.stripe('bay_front', 0, -5.35, 1.22, .07, 'lime', z=.008)
    for side in (-1, 1):
        scene.stripe(f'approach_{side}', side * .099, -5.23, .046, .25, 'teal',
                     yaw=side * -.66, z=.008)


def make_world(*, shadows=True, render_engine='ogre2'):
    sdf = ET.Element('sdf', version='1.10')
    world = add(sdf, 'world', name='engineering_center')
    physics = add(world, 'physics', name='amr_step', type='ignored')
    add(physics, 'max_step_size', .004)
    add(physics, 'real_time_factor', 1)
    for file, system in (
        ('physics', 'Physics'), ('user-commands', 'UserCommands'),
        ('scene-broadcaster', 'SceneBroadcaster'), ('imu', 'Imu'),
        ('contact', 'Contact'), ('sensors', 'Sensors'),
    ):
        plugin = add(world, 'plugin', filename=f'gz-sim-{file}-system',
                     name=f'gz::sim::systems::{system}')
        if system == 'Sensors':
            add(plugin, 'render_engine', render_engine)
    scene_node = add(world, 'scene')
    add(scene_node, 'ambient', '.62 .66 .70 1')
    add(scene_node, 'background', '.16 .21 .25 1')
    add(scene_node, 'shadows', str(shadows).lower())
    sun = add(world, 'light', name='architectural_key', type='directional')
    add(sun, 'pose', '0 0 8 0 0 0')
    add(sun, 'cast_shadows', str(shadows).lower())
    add(sun, 'diffuse', '.96 .94 .86 1')
    add(sun, 'specular', '.22 .23 .23 1')
    add(sun, 'direction', '-0.48 0.28 -1')
    fill = add(world, 'light', name='cool_fill', type='directional')
    add(fill, 'cast_shadows', 'false')
    add(fill, 'diffuse', '.20 .29 .36 1')
    add(fill, 'direction', '.55 -.3 -1')
    scene = Scene(world)
    layout(scene)
    ET.indent(sdf)
    return ET.tostring(sdf, encoding='unicode', xml_declaration=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--no-shadows', action='store_true')
    parser.add_argument('--render-engine', default='ogre2', choices=('ogre', 'ogre2'))
    args = parser.parse_args()
    args.output.write_text(make_world(shadows=not args.no_shadows,
                                      render_engine=args.render_engine), encoding='utf-8')


if __name__ == '__main__':
    main()
