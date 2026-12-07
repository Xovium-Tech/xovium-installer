"""One Gazebo pack preset shared by the wizard, CLI and model wrappers."""
import sys
import xml.etree.ElementTree as ET

from xovium.core import Error


DEFAULTS = dict(enabled=False, chemistry='lipo', cells=4, capacity_mah=5000,
                initial_soc=1.0, resistance_ohm=0.020, cutoff_cell_v=3.2,
                cutoff_delay_s=0.5, avionics_w=5, motor_efficiency=0.80,
                motor_reference_voltage_v=0, max_current_a=0, overcurrent_delay_s=0,
                ocv_curve='')


def curve_points(text):
    if not isinstance(text, str) or len(text) > 1023 or any(c in text for c in '\n\r\0'):
        raise Error('Invalid battery resting voltage curve.')
    if not text.strip():
        return []
    points = []
    for pair in text.split(','):
        try:
            soc, volts = map(float, pair.split())
        except ValueError as exc:
            raise Error('Use comma-separated pairs of charge fraction and cell voltage.') from exc
        if not (0 <= soc <= 1 and 0 < volts <= 4.2):
            raise Error('Curve charge must be 0..1 and cell voltage above 0 and at most 4.2 V.')
        if points and (soc <= points[-1][0] or volts < points[-1][1]):
            raise Error('Curve charge must strictly increase and voltage must not decrease.')
        points.append((soc, volts))
    if points[0][0] != 0 or points[-1][0] != 1:
        raise Error('The battery curve must start at charge 0 and end at 1.')
    return points


def validate(values):
    if not isinstance(values, dict) or set(values) - DEFAULTS.keys():
        raise Error('Unknown battery settings. Use the supported battery plugin fields.')
    pack = {**DEFAULTS, **values}
    if type(pack['enabled']) is not bool:
        raise Error('Battery enabled must be a boolean.')
    if pack['chemistry'] not in ('lipo', 'li_ion'):
        raise Error('Choose LiPo or Li-ion chemistry.')
    if pack['chemistry'] == 'li_ion' and 'cutoff_cell_v' not in values:
        pack['cutoff_cell_v'] = 2.8
    if type(pack['cells']) is not int or not 1 <= pack['cells'] <= 10:
        raise Error('PX4 supports 1..10 series cells in the battery bridge.')
    for key in DEFAULTS.keys() - {'enabled', 'chemistry', 'cells', 'ocv_curve'}:
        n = pack[key]
        if type(n) not in (int, float) or not 0 <= n <= sys.float_info.max:
            raise Error(f'Battery {key} must be finite and nonnegative.')
    if not pack['capacity_mah'] / 1000 > 0:
        raise Error('Battery capacity must be positive.')
    if pack['initial_soc'] > 1:
        raise Error('Initial battery charge must be between 0 and 1.')
    if not 0 < pack['motor_efficiency'] <= 1:
        raise Error('Motor efficiency must be above 0 and at most 1.')
    if pack['cutoff_cell_v'] >= 4.2:
        raise Error('Battery cutoff voltage must be below 4.2 V per cell.')
    curve_points(pack['ocv_curve'])
    return pack


def only_change(previous, config):
    """Compare saved selections independently of wizard protocol versions."""
    if not previous.get('gazebo_enabled'):
        return False
    before, after = previous.get('wizard', {}), config.get('wizard', {})
    if 'shared_selection' not in before or 'battery' not in after:
        return False
    if (set(previous['requested']) ^ set(config['requested'])) - {'gazebo-battery'}:
        return False
    if any(previous.get(k) != config.get(k) for k in previous.keys() | config.keys()
           if k not in ('wizard', 'requested')):
        return False

    def retained(data):
        # Per-simulator entries are derived from shared_selection.
        ignore = {'schema', 'jobs', 'battery', 'simulations'}
        return {'gazebo_camera': 'enhanced', 'unreal_scene': 'off', 'ros': False,
                **{k: v for k, v in data.items() if k not in ignore}}

    return retained(before) == retained(after)


def summary(config):
    pack = config.get('wizard', {}).get('battery', {})
    if not pack.get('enabled'):
        return 'Gazebo battery: disabled (PX4 default).'
    chemistry = 'Li-ion' if pack['chemistry'] == 'li_ion' else 'LiPo'
    return (f"Gazebo battery: {pack['cells']}S {chemistry}, {pack['capacity_mah']:g} mAh, "
            f"{pack['initial_soc']:.1%} initial charge, reported to PX4 on supported aircraft.")


def plugin_xml(values):
    pack = validate(values)
    plugin = ET.Element('plugin', filename='libDroneBatterySystem.so', name='xovium::DroneBatterySystem')
    for key, value in pack.items():
        if key not in ('enabled', 'ocv_curve'):
            ET.SubElement(plugin, key).text = str(value)
    points = curve_points(pack['ocv_curve'])
    if points:
        curve = ET.SubElement(plugin, 'ocv_curve')
        for soc, volts in points:
            ET.SubElement(curve, 'point').text = f'{soc} {volts}'
    return plugin
