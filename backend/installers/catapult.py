"""Install the fixed-wing launch hooks inside the two built-in SITL physics models."""
from xovium.core import Error

HEADER = 'shared/catapult/xovium_catapult.hpp'


def _insert(ctx, directory, edits):
    # Validate all anchors first. Keep unrelated checkout edits and make a
    # repair safe if the previous install stopped part way through staging.
    changed = {}
    for filename, anchor, before in edits:
        path = ctx.managed(directory + '/' + filename)
        value = changed.get(path) or path.read_text()
        if before + anchor in value:
            continue
        if value.count(anchor) != 1 or before in value:
            raise Error(f'Unsupported catapult integration in {path}. Check the simulator source version.')
        changed[path] = value.replace(anchor, before + anchor)
    header = ctx.copy_asset(HEADER, directory + '/xovium_catapult.hpp')
    for path, value in changed.items():
        path.write_text(value)
    return header


def sih_enabled(config):
    return bool(config.get('wizard', {}).get('catapult') and
                set(config['requested']).intersection({'sih-core', 'sih'}))


def sih(ctx):
    directory = 'px4/source/src/modules/simulation/simulator_sih'
    source = ctx.managed(directory + '/sih.cpp').read_text()
    # PX4 renamed the fixed-wing enum after 1.15.
    fixed_wing = next((name for name in ('FW', 'FixedWing') if 'VehicleType::' + name in source), None)
    if not fixed_wing:
        raise Error('Unsupported PX4 SIH vehicle types. Check the simulator source version.')
    return _insert(ctx, directory, [
        ('sih.hpp', '#include <uORB/Subscription.hpp>',
         '#include "xovium_catapult.hpp"\n#include <uORB/topics/actuator_armed.h>\n'),
        ('sih.hpp', '\tvoid parameters_updated();',
         '\txovium::Catapult _xovium_catapult;\n'
         '\tuORB::Subscription _xovium_armed_sub{ORB_ID(actuator_armed)};\n'
         '\tactuator_armed_s _xovium_armed{};\n'),
        ('sih.cpp', '\tequations_of_motion(dt);',
         f'\tif (_vehicle == VehicleType::{fixed_wing} && _xovium_catapult.enabled()) {{\n'
         '\t\t_xovium_armed_sub.update(&_xovium_armed);\n'
         '\t\tconst float launch = static_cast<float>(_xovium_catapult.forward(_xovium_armed.armed, dt, _MASS));\n'
         '\t\t_T_B += Vector3f(launch, 0.f, -2.f * launch);\n'
         '\t}\n\n'),
    ])


def ardupilot(ctx):
    return _insert(ctx, 'ardupilot/source/libraries/SITL', [
        ('SIM_Plane.h', '#include "SIM_Aircraft.h"', '#include "xovium_catapult.hpp"\n'),
        ('SIM_Plane.h', '    bool have_launcher;', '    xovium::Catapult xovium_catapult;\n'),
        ('SIM_Plane.cpp', '    if (have_launcher) {',
         '    if (xovium_catapult.enabled()) {\n'
         '        const bool armed = AP_HAL::get_HAL().util->get_soft_armed();\n'
         '        const float launch = static_cast<float>(xovium_catapult.forward(armed, frame_time_us * 1.0e-6, mass));\n'
         '        force.x += launch;\n'
         '        force.z -= 2.0f * launch;\n'
         '    }\n\n'),
    ])
