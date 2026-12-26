"""Generate the Harmonic world with matching collision and visual geometry."""

import math
import xml.etree.ElementTree as ET


WORLD = 'smart_conveyor'
CAMERA_X = -1.52
CAMERA_Z = 2.534
CAMERA_FRAME = 'inspection_mast/structure/rgb_camera'
BELT_TOP = 1.03
BELT_EDGE = -0.16
BRAKE_X = -0.44
BINS = {'red': -1.08, 'green': -0.36, 'blue': 0.36, 'unknown': 1.08}
COLORS = {
    'red': (0.89, 0.15, 0.18), 'green': (0.15, 0.66, 0.32),
    'blue': (0.15, 0.42, 0.91), 'unknown': (0.52, 0.39, 0.69),
}
DARK = (0.09, 0.12, 0.15)
METAL = (0.51, 0.58, 0.62)
YELLOW = (0.95, 0.57, 0.10)


def element(parent, tag, value=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if value is not None:
        if isinstance(value, bool):
            value = str(value).lower()
        if isinstance(value, (tuple, list)):
            value = ' '.join(map(str, value))
        child.text = str(value)
    return child


def part(parent, name, pose, shape, dimensions, color, friction=0.25, solid=True):
    """Make one rigid collision/visual primitive in the link frame."""
    for kind in (('collision', 'visual') if solid else ('visual',)):
        entity = element(parent, kind, name=f'{name}_{kind}')
        element(entity, 'pose', pose)
        geometry = element(element(entity, 'geometry'), shape)
        if shape == 'box':
            element(geometry, 'size', dimensions)
        else:
            element(geometry, 'radius', dimensions[0])
            element(geometry, 'length', dimensions[1])
        if kind == 'visual':
            material = element(entity, 'material')
            element(material, 'ambient', (*color, 1))
            element(material, 'diffuse', (*color, 1))
        else:
            ode = element(element(element(entity, 'surface'), 'friction'), 'ode')
            element(ode, 'mu', friction)
            element(ode, 'mu2', friction)


def box(link, name, xyz, dimensions, color, friction=0.25, solid=True, pitch=0):
    part(link, name, (*xyz, 0, pitch, 0), 'box', dimensions, color, friction, solid)


def static_link(world, name, pose=None):
    model = element(world, 'model', name=name)
    if pose:
        element(model, 'pose', pose)
    element(model, 'static', True)
    return element(model, 'link', name='structure')


def plugin(parent, file, name):
    return element(parent, 'plugin', filename=file, name=name)


def conveyor(world):
    frame = static_link(world, 'conveyor_frame')
    for x in (-2.82, -0.69):
        for y in (-0.25, 0.25):
            box(frame, f'foot_{x}_{y}', (x, y, 0.055), (0.23, 0.26, 0.11), DARK)
            box(frame, f'leg_{x}_{y}', (x, y, 0.50), (0.11, 0.11, 0.90), METAL)
        box(frame, f'brace_{x}', (x, 0, 0.49), (0.095, 0.59, 0.10), METAL)
    for y in (-0.294, 0.294):
        box(frame, f'beam_{y}', (-1.71, y, 0.88), (3.03, 0.075, 0.13), METAL)
        box(frame, f'rail_{y}', (-1.72, y, 1.057), (2.92, 0.034, 0.063), YELLOW)
    for name, x in [('drive', -2.96), ('return', -0.395)]:
        part(frame, f'{name}_roller', (x, 0, 0.940, math.pi / 2, 0, 0),
             'cylinder', (0.083, 0.54), (0.25, 0.30, 0.36))
    length = BELT_EDGE - (-3.15)
    box(frame, 'belt', (BELT_EDGE - length / 2, 0, BELT_TOP - 0.025),
        (length, 0.55, 0.05), DARK, friction=0.035)
    box(frame, 'return_belt', (-1.6775, 0, 0.833), (2.565, 0.52, 0.028), DARK)
    for x in (-2.55, -2.36, -0.64, -0.46):
        for y in (-0.238, 0.238):
            box(frame, f'belt_mark_{x}_{y}', (x, y, BELT_TOP + 0.0006),
                (0.061, 0.018, 0.001), (0.28, 0.33, 0.36), solid=False)


def camera(world, config):
    mast = static_link(world, 'inspection_mast')
    box(mast, 'column', (CAMERA_X, 0.62, 1.30), (0.07, 0.075, 2.60), METAL)
    box(mast, 'foot', (CAMERA_X, 0.62, 0.05), (0.25, 0.26, 0.10), DARK)
    box(mast, 'crossbar', (CAMERA_X, 0.31, 2.64), (0.066, 0.69, 0.065), METAL)
    box(mast, 'camera_housing', (CAMERA_X, 0, 2.602), (0.21, 0.26, 0.10), DARK)
    box(mast, 'camera_face', (CAMERA_X, 0, 2.551), (0.14, 0.15, 0.018), YELLOW)
    for x in (CAMERA_X - 0.30, CAMERA_X + 0.30):
        for y in (-0.235, 0.235):
            box(mast, f'vision_zone_{x}_{y}', (x, y, BELT_TOP + 0.001),
                (0.025, 0.053, 0.002), YELLOW, solid=False)
    sensor = element(mast, 'sensor', type='camera', name='rgb_camera')
    element(sensor, 'pose', (CAMERA_X, 0, CAMERA_Z, 0, math.pi / 2, 0))
    element(sensor, 'always_on', True)
    element(sensor, 'visualize', False)
    element(sensor, 'topic', '/conveyor_camera')
    element(sensor, 'update_rate', config['camera_rate'])
    optics = element(sensor, 'camera')
    element(optics, 'camera_info_topic', '/conveyor_camera_info')
    element(optics, 'horizontal_fov', 0.65)
    element(optics, 'visibility_mask', 1073741823)
    image = element(optics, 'image')
    element(image, 'width', config['camera_width'])
    element(image, 'height', config['camera_height'])
    element(image, 'format', 'R8G8B8')
    clipping = element(optics, 'clip')
    element(clipping, 'near', 0.05)
    element(clipping, 'far', 6.0)


def diverter(world):
    stand = static_link(world, 'diverter_pedestal')
    box(stand, 'pad', (-0.05, 0, 0.045), (0.34, 0.37, 0.09), DARK)
    part(stand, 'pivot_post', (0, 0, 0.35, 0, 0, 0), 'cylinder', (0.067, 0.59), METAL)

    model = element(world, 'model', name='diverter')
    element(model, 'pose', (0, 0, 0.780, 0, 0, 0))
    link = element(model, 'link', name='chute')
    inertial = element(link, 'inertial')
    element(inertial, 'mass', 2.0)
    inertia = element(inertial, 'inertia')
    for axis, value in (('ixx', 0.06), ('iyy', 0.24), ('izz', 0.25)):
        element(inertia, axis, value)
    slope = 0.31
    angle = math.atan(slope)
    length = 1.16 / math.cos(angle)
    box(link, 'slide', (0.36, 0, -slope * 0.36), (length, 0.381, 0.032),
        (0.62, 0.67, 0.70), friction=0.075, pitch=angle)
    for y in (-0.186, 0.186):
        box(link, f'guide_{y}', (0.39, y, -slope * 0.39 + 0.054),
            (1.10 / math.cos(angle), 0.029, 0.108), YELLOW, pitch=angle)
    box(link, 'inlet_backstop', (-0.212, 0, 0.082), (0.025, 0.34, 0.075), YELLOW)
    joint = element(model, 'joint', type='revolute', name='chute_joint')
    element(joint, 'parent', 'world')
    element(joint, 'child', 'chute')
    axis = element(joint, 'axis')
    element(axis, 'xyz', (0, 0, 1))
    limit = element(axis, 'limit')
    element(limit, 'lower', -1.22)
    element(limit, 'upper', 1.22)
    element(limit, 'effort', 12.0)
    element(limit, 'velocity', 4.0)
    element(element(axis, 'dynamics'), 'damping', 0.15)


def bins(world, plant):
    for name, angle in BINS.items():
        radius, length, width, wall = 1.23, 0.71, 0.58, 0.03
        x, y = radius * math.cos(angle), radius * math.sin(angle)
        cup = static_link(world, f'bin_{name}', (x, y, 0, 0, 0, angle))
        color = COLORS[name]
        box(cup, 'floor', (0, 0, 0.095), (length, width, 0.11), color, friction=0.32)
        for sign in (-1, 1):
            box(cup, f'side_{sign}', (0, sign * (width - wall) / 2, 0.280),
                (length, wall, 0.26), color)
        box(cup, 'entry', (-(length - wall) / 2, 0, 0.247),
            (wall, width - 2 * wall, 0.195), color)
        box(cup, 'end', ((length - wall) / 2, 0, 0.280),
            (wall, width - 2 * wall, 0.26), color)
        box(cup, 'lip', ((length - wall) / 2, 0, 0.422),
            (wall + 0.016, width, 0.024), color)
        bin_cfg = element(plant, 'bin', name=name)
        element(bin_cfg, 'pose', (x, y, 0, 0, 0, angle))
        element(bin_cfg, 'interior', (length - 2 * wall, width - 2 * wall, 0.30))


def make_world(config):
    sdf = ET.Element('sdf', version='1.10')
    world = element(sdf, 'world', name=WORLD)
    physics = element(world, 'physics', type='dart', name='line_physics')
    element(physics, 'max_step_size', config['physics_step'])
    element(physics, 'real_time_factor', config['real_time_factor'])
    element(world, 'gravity', (0, 0, -9.81))
    scene = element(world, 'scene')
    element(scene, 'ambient', (0.62, 0.62, 0.62, 1))
    element(scene, 'background', (0.17, 0.21, 0.26, 1))
    element(scene, 'shadows', True)
    element(scene, 'grid', False)

    gui = element(world, 'gui', fullscreen='0')
    view = plugin(gui, 'MinimalScene', 'Smart Conveyor')
    element(view, 'engine', 'ogre2')
    element(view, 'ambient_light', (0.62, 0.62, 0.62))
    element(view, 'background_color', (0.17, 0.21, 0.26))
    element(view, 'camera_pose', (-0.65, -3.55, 3.55, 0, 0.71, 1.63))
    view_cfg = element(view, 'gz-gui')
    element(view_cfg, 'title', 'Smart Conveyor')
    element(view_cfg, 'property', False, type='bool', key='showTitleBar')
    element(view_cfg, 'property', 'docked', type='string', key='state')
    for library, name in (('GzSceneManager', 'Scene manager'),
                          ('InteractiveViewControl', 'View control')):
        settings = element(plugin(gui, library, name), 'gz-gui')
        element(settings, 'property', False, type='bool', key='showTitleBar')
        element(settings, 'property', False, type='bool', key='resizable')
        element(settings, 'property', 5, type='double', key='width')
        element(settings, 'property', 5, type='double', key='height')
        element(settings, 'property', 'floating', type='string', key='state')
    control = plugin(gui, 'WorldControl', 'Simulation control')
    controls = element(control, 'gz-gui')
    element(controls, 'property', False, type='bool', key='showTitleBar')
    element(controls, 'property', False, type='bool', key='resizable')
    element(controls, 'property', 60, type='double', key='height')
    element(controls, 'property', 1, type='double', key='z')
    element(controls, 'property', 'floating', type='string', key='state')
    anchors = element(controls, 'anchors', target='Smart Conveyor')
    element(anchors, 'line', own='left', target='left')
    element(anchors, 'line', own='bottom', target='bottom')
    element(control, 'play_pause', True)
    element(control, 'step', False)
    element(control, 'start_paused', False)
    element(control, 'use_event', True)

    for system, library in (('Physics', 'physics'), ('UserCommands', 'user-commands'),
                            ('SceneBroadcaster', 'scene-broadcaster'), ('Sensors', 'sensors')):
        system_plugin = plugin(world, f'gz-sim-{library}-system',
                               f'gz::sim::systems::{system}')
        if system == 'Sensors':
            element(system_plugin, 'render_engine', 'ogre2')
    light = element(world, 'light', name='workshop_sun', type='directional')
    element(light, 'cast_shadows', True)
    element(light, 'pose', (0, 0, 6, 0, 0, 0))
    element(light, 'diffuse', (0.82, 0.82, 0.82, 1))
    element(light, 'specular', (0.19, 0.19, 0.19, 1))
    element(light, 'direction', (-0.20, 0.25, -0.94))
    ground = static_link(world, 'workshop_floor')
    box(ground, 'concrete', (0, 0, -0.11), (30, 30, 0.22), (0.33, 0.38, 0.43))
    box(ground, 'cell_pad', (-0.86, 0, 0.003), (5.0, 3.40, 0.006),
        (0.23, 0.27, 0.32), solid=False)
    conveyor(world)
    camera(world, config)
    diverter(world)
    plant = plugin(world, 'libsmart_conveyor_system.so', 'smart_conveyor::ConveyorSystem')
    for key in ('start_running', 'initial_speed', 'max_speed', 'spawn_interval',
                'startup_delay', 'max_parts', 'collection_delay', 'transfer_timeout'):
        element(plant, key, config[key])
    element(plant, 'sequence', config['sequence'])
    element(plant, 'belt_top', BELT_TOP)
    element(plant, 'belt_edge', BELT_EDGE)
    element(plant, 'brake_x', BRAKE_X)
    bins(world, plant)
    ET.indent(sdf)
    return ET.tostring(sdf, encoding='unicode', xml_declaration=True)
