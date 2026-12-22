"""Visual joints for the fixed-wing HIL adapter, in model FLU metres/radians.

Gazebo servo_0/1 are the two roll surfaces; servo_2 is pitch. The HIL
adapter has one roll channel, so it expands that channel with Gazebo's
opposing allocation signs. Uncontrolled SDF joints stay at their rest pose.
"""
import json
import math
import re
import xml.etree.ElementTree as ET
from geometry import matrix


def definitions(document, adapter):
    if adapter != 'rc_cessna':
        return []
    links = {link['name']: link for link in document.get('links', [])}
    drives = {}
    for plugin in document.get('plugins', []):
        if plugin.get('target', 'gazebo') not in ('gazebo', 'all', '*'):
            continue
        xml = ET.fromstring(plugin['xml']) if plugin.get('xml') else None
        if xml is None:
            continue
        kind = plugin.get('name', '').split('::')[-1]
        if kind == 'JointPositionController':
            # These are the topics published by PX4's GZMixingInterfaceServo.
            mapping = {'servo_0': (0, -math.pi / 4), 'servo_1': (0, math.pi / 4),
                       'servo_2': (1, math.pi / 4)}
            topic = xml.findtext('sub_topic', '')
            if topic in mapping:
                control, gain = mapping[topic]
                drives[xml.findtext('joint_name')] = dict(control=control, gain=gain,
                    motor=False, time_up=0.0, time_down=0.0)
        elif kind == 'MulticopterMotorModel' and xml.findtext('motorNumber', '0') == '0':
            if xml.findtext('motorType', 'velocity') != 'velocity':
                continue
            speed = float(xml.findtext('maxRotVelocity', '838'))
            slowdown = float(xml.findtext('rotorVelocitySlowdownSim', '10'))
            up = float(xml.findtext('timeConstantUp', '0.0125'))
            down = float(xml.findtext('timeConstantDown', '0.025'))
            if any(not math.isfinite(v) or v <= 0 for v in (speed, slowdown, up, down)):
                raise ValueError('Invalid Gazebo motor animation settings')
            direction = xml.findtext('turningDirection', 'cw')
            if direction not in ('cw', 'ccw'):
                raise ValueError('Invalid Gazebo motor turning direction')
            drives[xml.findtext('jointName')] = dict(control=3, motor=True,
                gain=(-1 if direction == 'cw' else 1) * speed / slowdown,
                time_up=up, time_down=down)
    result = []
    for joint in document.get('joints', []):
        if joint['name'] not in drives or joint.get('type') not in ('revolute', 'continuous'):
            continue
        xml = ET.fromstring(joint['xml'])
        axis_xml = xml.find('axis/xyz')
        axis = list(map(float, axis_xml.text.split())) if axis_xml is not None else [0, 0, 1]
        pose = matrix(' '.join(map(str, joint['pose'])))
        frame = axis_xml.get('expressed_in', '') if axis_xml is not None else ''
        rotation = pose
        if frame == '__model__' or xml.findtext('axis/use_parent_model_frame', '0') in ('1', 'true'):
            rotation = matrix('0 0 0 0 0 0')
        elif frame in links:
            rotation = matrix(' '.join(map(str, links[frame]['pose'])))
        elif frame:
            raise ValueError('Unsupported animation axis frame: ' + frame)
        if len(axis) != 3 or not all(math.isfinite(v) for v in axis):
            raise ValueError('Invalid animation joint axis')
        axis = [sum(rotation[i][j] * axis[j] for j in range(3)) for i in range(3)]
        length = math.sqrt(sum(v * v for v in axis))
        if length < 1e-12:
            raise ValueError('Animation joint axis must be nonzero')
        index = next(i for i, link in enumerate(document['links']) if link['name'] == joint['child'])
        name = re.sub(r'[^A-Za-z0-9_]', '_', joint['child']) or 'model'
        if name[0].isdigit():
            name = '_' + name
        lower = float(xml.findtext('axis/limit/lower', '-1e16'))
        upper = float(xml.findtext('axis/limit/upper', '1e16'))
        if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
            raise ValueError('Invalid animation joint limits')
        result.append(dict(joint=joint['name'], link=joint['child'],
            prim=f'link_{index}_{name}', pivot=[pose[i][3] for i in range(3)],
            axis=[v / length for v in axis], lower=lower, upper=upper, **drives[joint['name']]))
    return result


def usd_overrides(animations):
    lines = []
    for animation in animations:
        lines += ['        over ' + json.dumps(animation['prim']), '        {',
                  '            custom string xovium:animation = ' + json.dumps(json.dumps(animation)),
                  '        }']
    return lines


def unreal_parts(target, document, animations):
    """Re-express exported UE-local OBJ vertices as canonical FLU for FBX.

    Keep each visual's local origin; scene.json supplies its rest transform.
    The original exporter already preserves materials and texture references.
    """
    scene_path = target / 'scene.json'
    scene = json.loads(scene_path.read_text())
    if len(scene['meshes']) != len(document['visuals']):
        raise ValueError('Unreal visual manifest does not match the model')
    scene['animations'] = animations
    for index, (entry, visual) in enumerate(zip(scene['meshes'], document['visuals'])):
        source = target / entry['file']
        output = source.with_name(f'animated_{index}.obj')
        lines = []
        for line in source.read_text().splitlines():
            fields = line.split()
            if fields and fields[0] in ('v', 'vn'):
                x, y, z = map(float, fields[1:4])
                scale = .01 if fields[0] == 'v' else 1
                line = fields[0] + ' ' + ' '.join(format(v * scale, '.17g') for v in (x, -y, z))
            elif fields and fields[0] == 'f':
                line = 'f ' + ' '.join(reversed(fields[1:]))
            lines.append(line)
        output.write_text('\n'.join(lines) + '\n')
        output.with_suffix('.mtl').write_bytes(source.with_suffix('.mtl').read_bytes())
        entry.update(link=visual['link'], animated_file=str(output.relative_to(target).with_suffix('.fbx')),
                     asset=f'visual_{index}')
    scene_path.write_text(json.dumps(scene, indent=2) + '\n')
