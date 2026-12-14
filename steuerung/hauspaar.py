"""Combine the two original Gazebo worlds without changing either source model."""
import argparse
from copy import deepcopy
from pathlib import Path
import random
import runpy
import xml.etree.ElementTree as ET

import yaml


HERE = Path(__file__).resolve().parent
SIM = HERE.parent / 'simulation_integration' / 'pv_simulation'
WORLD = 'both_world'
HOUSES = ('house_01', 'house_02')


def layout():
    """Read both source poses and apply the same east offset to the second house and its hotspots."""
    for house in HOUSES:
        world = ET.parse(SIM / 'worlds' / (house + '.sdf')).find('world')
        include, = [item for item in world.findall('include')
                    if item.findtext('uri') == 'model://' + house]
        x, y, z, roll, pitch, yaw = map(float, include.findtext('pose').split())
        if any((roll, pitch, yaw)) or x <= 0:
            raise ValueError(f'Unerwartete Ausgangsposition von {house}')
        # Keep the original orientation, move the second house west of takeoff.
        offset = -2 * x if house == 'house_02' else 0.
        yield house, include, (x + offset, y, z), offset


def prepare(directory):
    """Generate a common world and matching RViz files in the runtime directory."""
    directory.mkdir(parents=True, exist_ok=True)
    scene = ET.parse(SIM / 'worlds/house_01.sdf')
    world = scene.find('world')
    world.set('name', WORLD)
    for old in list(world.findall('include')):
        if old.findtext('uri') == 'model://house_01':
            world.remove(old)
    robot = ET.parse(HERE / 'rviz/haus.urdf')
    robot.getroot().set('name', 'both_houses')
    link = robot.find('link')
    templates = list(link)
    for item in templates:
        link.remove(item)
    for house, include, pose, _ in layout():
        xyz = ' '.join(f'{v:g}' for v in pose)
        include.find('pose').text = xyz + ' 0 0 0'
        world.append(include)
        for template in templates:
            item = deepcopy(template)
            item.set('name', house + '_' + item.tag)
            item.find('origin').set('xyz', xyz)
            mesh = item.find('geometry/mesh')
            mesh.set('filename', mesh.get('filename').replace('house_01', house))
            link.append(item)
    scene.write(directory / 'both.sdf', encoding='utf-8', xml_declaration=True)
    robot.write(directory / 'haus.urdf', encoding='utf-8', xml_declaration=True)
    with (HERE / 'rviz/hausansicht.rviz').open() as stream:
        rviz = yaml.safe_load(stream)
    view = rviz['Visualization Manager']['Views']['Current']
    view.update({'Distance': 64., 'Pitch': 0.88, 'Yaw': 4.712389,
                 'Focal Point': {'X': -5., 'Y': 0., 'Z': 3.}})
    (directory / 'hausansicht.rviz').write_text(yaml.safe_dump(rviz, sort_keys=False))


def main():
    """Validate both candidate grids before generating files or placing the requested hotspots."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--house', choices=['both'], required=True)
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--check-world', choices=[WORLD])
    parser.add_argument('--prepare', type=Path)
    args = parser.parse_args()
    helper = runpy.run_path(str(SIM / 'scripts/spawn_random_hotspots.py'))
    with (SIM / 'config/hotspot_candidates.yaml').open() as stream:
        configs = yaml.safe_load(stream)
    planned = []
    for house, _, _, offset in layout():
        candidates = helper['build_candidates'](configs[house])
        if not 0 <= args.count <= len(candidates):
            parser.error(f'{house} erlaubt 0 bis {len(candidates)} Hotspots.')
        for point in random.Random(args.seed).sample(candidates, args.count):
            point['x'] = round(point['x'] + offset, 4)
            r, c = point['cell']
            planned.append((f'pv_hotspot_{house}_r{r}_c{c}', point))
    if args.prepare:
        prepare(args.prepare)
        return
    if args.check_world:
        return
    for name, point in planned:
        if not helper['spawn_hotspot'](WORLD, name, point):
            raise SystemExit(f'Hotspot konnte nicht erzeugt werden: {name}')
        print(f'{name} bei {point["x"]}, {point["y"]}, {point["z"]}')


if __name__ == '__main__':
    main()
