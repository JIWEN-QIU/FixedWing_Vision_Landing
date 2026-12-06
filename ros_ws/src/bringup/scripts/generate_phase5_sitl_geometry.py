#!/usr/bin/env python3
"""Extract declared SITL runway geometry only; never start any simulation.

Remaining operational limits deliberately stay null. The source rectangle is
visual-only, not proof of braking distance, landing capability or flight safety.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def finite(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError('non-finite geometry/origin')
    return result

def extract(project, environment=None):
    environment = os.environ if environment is None else environment
    project = Path(project)
    sim = project / 'PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic'
    paths = {
        'world': project / 'ros_ws/src/fixedwing_sim/worlds/phase3_grass_runway_3m.world',
        'vehicle': sim / 'models/phase3_steerable_plane/phase3_steerable_plane.sdf',
        'gps_model': sim / 'models/gps/gps.sdf',
        'gps_source': sim / 'src/gazebo_gps_plugin.cpp',
        'projection_source': sim / 'include/common.h',
        'parameter_source': project / 'PX4-Autopilot/src/modules/fw_mode_manager/fw_mode_manager_params.c',
    }
    world = ET.parse(paths['world']).getroot().find('world')
    model = world.find("model[@name='grass_field_with_runway']")
    link = model.find("link[@name='ground_link']")
    visual = link.find("visual[@name='runway_visual']")
    model_pose = [finite(x) for x in model.findtext('pose', '0 0 0 0 0 0').split()]
    link_pose = [finite(x) for x in link.findtext('pose', '0 0 0 0 0 0').split()]
    pose = [finite(x) for x in visual.findtext('pose', '0 0 0 0 0 0').split()]
    size = [finite(x) for x in visual.findtext('geometry/box/size').split()]
    if len(pose) != 6 or len(size) != 3 or any(x <= 0 for x in size):
        raise ValueError('invalid runway rectangle')
    # Only the verified origin-centred flat scenario is supported; do not
    # silently project translated or nested rotations with the wrong frame.
    if model_pose != [0.0] * 6 or link_pose != [0.0] * 6 or any(pose[i] != 0 for i in (0, 1, 3, 4)):
        raise ValueError('translated/tilted runway requires separate frame derivation')
    vehicle = ET.parse(paths['vehicle']).getroot()
    if vehicle.find(".//include/uri[.='model://gps']") is None:
        raise ValueError('vehicle GPS origin model changed')
    gps = ET.parse(paths['gps_model']).getroot().find(".//plugin[@name='gps_plugin']")
    if gps is None:
        raise ValueError('GPS plugin not found')
    common = paths['projection_source'].read_text()
    if 'pos.Y() / earth_radius' not in common or 'pos.X() / earth_radius' not in common:
        raise ValueError('GPS ENU projection implementation changed')
    gps_source = paths['gps_source'].read_text()
    for name in ('LAT', 'LON', 'ALT'):
        if 'std::getenv("PX4_HOME_' + name + '")' not in gps_source:
            raise ValueError('GPS environment precedence changed')
    spherical = world.find('spherical_coordinates')
    axes = [('LAT', 'Latitude', 'latitude_deg', -90, 90),
            ('LON', 'Longitude', 'longitude_deg', -180, 180),
            ('ALT', 'Altitude', 'elevation', -10000, 10000)]
    origin, provenance = {}, {}
    # Actual plugin regards world coordinates as present only for nonzero
    # latitude (common.h checkWorldHomePosition); zero latitude falls back.
    world_valid = spherical is not None and finite(spherical.findtext('latitude_deg', '0')) != 0
    for env_suffix, suffix, world_key, low, high in axes:
        key = 'PX4_HOME_' + env_suffix
        if key in environment:
            value = finite(environment[key])
            source = 'environment:' + key
        elif world_valid:
            value = finite(spherical.findtext(world_key))
            source = 'world:spherical_coordinates/' + world_key
        elif gps.find('home' + suffix) is not None:
            value = finite(gps.findtext('home' + suffix))
            source = 'gps_model:home' + suffix
        else:
            match = re.search(r'kDefaultHome' + suffix + r'\s*=\s*([-+0-9.]+)', common)
            if match is None:
                raise ValueError('GPS default missing: ' + suffix)
            value = finite(match.group(1))
            source = 'projection_source:kDefaultHome' + suffix
        if not low <= value <= high:
            raise ValueError('origin outside valid range: ' + key)
        origin[key] = value
        provenance[key] = source
    launcher = project / 'ros_ws/src/bringup/scripts/start_phase5_full_sitl.py'
    import runpy
    parameters = {name: None for name in runpy.run_path(str(launcher))['REQUIRED']}
    heading = (90.0 - math.degrees(pose[5])) % 360.0
    parameters.update(P5G_RWY_LAT=round(origin['PX4_HOME_LAT'] * 1e7),
                      P5G_RWY_LON=round(origin['PX4_HOME_LON'] * 1e7),
                      P5G_RWY_HDG=heading, P5G_RWY_LEN=size[0], P5G_RWY_WID=size[1])
    evidence = {
        'source_sha256': {name: {'path': str(path), 'sha256': digest(path)} for name, path in paths.items()},
        'origin': origin, 'origin_source': provenance,
        'environment_override_snapshot': {key: environment.get(key) for key in origin},
        'runway_local_pose': pose, 'runway_visual_size': size,
        'declared_axis_true_heading_deg': heading,
        'opposite_runway_direction_deg': (heading + 180.0) % 360.0,
        'direction_note': 'world visual +length axis; operator must confirm desired landing direction',
        'unresolved_parameters': [name for name, value in parameters.items() if value is None],
        'limitations': ['source-derived static geometry only; no simulation run',
                       'visual rectangle is not a physical runway collision surface',
                       'ground box is not proof of entire approach obstacle clearance',
                       'environment overrides must match subsequent actual startup',
                       'no measured abort bound or rollout/safety-margin inference'],
    }
    return {'parameters': parameters, 'abort_watchdog_evidence': None}, evidence


KNOWN_WORLD_SHA256 = 'cdccdbb749f4afe9c35087232e05d179e3ff4fb2ee7b8de07cc0260b2eaf14f9'

def normal_profile(project, environment=None):
    configuration, evidence = extract(project, environment)
    if evidence['source_sha256']['world']['sha256'] != KNOWN_WORLD_SHA256:
        raise ValueError('normal simulation profile requires the verified Phase3 world; changed world needs explicit review/config')
    world = ET.parse(Path(project) / 'ros_ws/src/fixedwing_sim/worlds/phase3_grass_runway_3m.world').getroot().find('world')
    collision = world.find("model[@name='grass_field_with_runway']/link[@name='ground_link']/collision[@name='grass_ground_collision']")
    pose = [finite(x) for x in collision.findtext('pose').split()]
    size = [finite(x) for x in collision.findtext('geometry/box/size').split()]
    ground_top = pose[2] + size[2] / 2
    parameters = configuration['parameters']
    parameters.update(P5G_RWY_LMAR=0.0, P5G_RWY_LOMAR=0.0, P5G_RWY_ROLL=0.0,
                      P5G_CLR_ELEV=evidence['origin']['PX4_HOME_ALT'] + ground_top,
                      P5G_CLR_ZONE=0.0, P5G_CLR_REQ=0.0,
                      P5G_LIM_SEP=0.0, P5G_LIM_APPR=100000.0, P5G_ABRT_WDOG=0.0)
    configuration['profile'] = 'normal-simulation'
    configuration['source_sha256'] = evidence['source_sha256']
    evidence['unresolved_parameters'] = []
    evidence['protection_omissions'] = [
        'no additional lateral/longitudinal runway margins or reserved rollout distance',
        'no additional height clearance or minimum capture separation',
        '100000m approach ceiling is the declared parameter maximum, not a measured capability',
        'abort transition watchdog unresolved (zero), retains existing fault/alarm behavior',
        'ground elevation comes from verified flat world collision top; no aircraft/site clearance certificate',
    ]
    evidence['profile'] = 'normal-simulation'
    return configuration, evidence

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', default=str(Path(__file__).resolve().parents[4]))
    parser.add_argument('--profile', choices=('normal-simulation', 'strict'), default='normal-simulation')
    parser.add_argument('--config-output', required=True)
    parser.add_argument('--evidence-output', required=True)
    args = parser.parse_args()
    try:
        configuration, evidence = (normal_profile(args.project) if args.profile == 'normal-simulation' else extract(args.project))
        for destination, data in ((args.config_output, configuration), (args.evidence_output, evidence)):
            with open(destination, 'x', encoding='utf-8') as handle:
                json.dump(data, handle, indent=2)
                handle.write('\n')
    except (ValueError, OSError, ET.ParseError) as error:
        parser.error(str(error))
    print('Normal simulation geometry ready; omitted engineering margins and unresolved watchdog are explicitly recorded' if args.profile == 'normal-simulation' else 'Known geometry extracted; operational bounds remain unspecified')

if __name__ == '__main__':
    main()
