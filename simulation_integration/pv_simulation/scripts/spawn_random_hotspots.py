#!/usr/bin/env python3
"""Spawnt zufaellige PV-Hotspots auf gueltigen Panel-Positionen in Gazebo."""

import argparse
import math
import pathlib
import random
import subprocess
import sys
import yaml


def rpy_to_quat(roll: float, pitch: float, yaw: float):
    """Convert roll, pitch and yaw in radians to the Gazebo quaternion order x, y, z, w."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,  # x
        cr * sp * cy + sr * cp * sy,  # y
        cr * cp * sy - sr * sp * cy,  # z
        cr * cp * cy + sr * sp * sy,  # w
    )


def build_candidates(cfg: dict):
    """Expand the panel grid in world coordinates and skip excluded one-based cells."""
    x0, y0, z0 = cfg['origin']
    roll, pitch, yaw = cfg['rpy']
    dx, dy, dz = cfg['dx'], cfg['dy'], cfg.get('dz', 0.0)
    excluded = {tuple(rc) for rc in cfg.get('exclude', [])}

    candidates = []
    for r in range(1, cfg['rows'] + 1):
        for c in range(1, cfg['cols'] + 1):
            if (r, c) in excluded:
                continue
            candidates.append({
                'cell': (r, c),
                'x': round(x0 + (c - 1) * dx, 4),
                'y': round(y0 + (r - 1) * dy, 4),
                'z': round(z0 + (r - 1) * dz, 4),
                'rpy': (roll, pitch, yaw),
            })
    return candidates


def spawn_hotspot(world_name: str, name: str, cand: dict) -> bool:
    """Ask the selected Gazebo world to create one named emitter and check the response."""
    qx, qy, qz, qw = rpy_to_quat(*cand['rpy'])
    req = (
        f'sdf_filename: "model://pv_hotspot", name: "{name}", '
        f'pose: {{position: {{x: {cand["x"]}, y: {cand["y"]}, z: {cand["z"]}}}, '
        f'orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}}}'
    )
    cmd = [
        'gz', 'service', '-s', f'/world/{world_name}/create',
        '--reqtype', 'gz.msgs.EntityFactory',
        '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000',
        '--req', req,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    return res.returncode == 0 and 'data: true' in res.stdout


def main():
    """Resolve the house, seed and requested count before contacting Gazebo."""
    default_cfg = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'hotspot_candidates.yaml'
    parser = argparse.ArgumentParser(description='Zufaellige PV-Hotspots in Gazebo spawnen')
    parser.add_argument('--house', default='house_01', help='Haus-Schluessel aus YAML (default: house_01)')
    parser.add_argument('--count', type=int, default=1, help='Anzahl der Hotspots (default: 1)')
    parser.add_argument('--seed', type=int, default=None, help='Optionaler Zufalls-Seed fuer Reproduzierbarkeit')
    parser.add_argument('--spawn-all', action='store_true', help='Alle gueltigen Panel-Positionen zum Ausrichten spawnen')
    parser.add_argument('--config', type=pathlib.Path, default=default_cfg)
    parser.add_argument('--check-world', help='Nur Welt und Anzahl validieren, nichts erzeugen')
    args = parser.parse_args()

    with args.config.open('r', encoding='utf-8') as f:
        all_cfg = yaml.safe_load(f)

    if args.house not in all_cfg:
        print(f'Fehler: "{args.house}" nicht in {args.config} gefunden.', file=sys.stderr)
        sys.exit(1)

    cfg = all_cfg[args.house]
    candidates = build_candidates(cfg)

    if not args.spawn_all and not 0 <= args.count <= len(candidates):
        parser.error(f'Für {args.house} sind 0 bis {len(candidates)} Hotspots möglich.')
    if args.check_world is not None:
        if cfg['world_name'] != args.check_world:
            parser.error('Weltname in YAML und SDF weicht ab.')
        return

    if args.spawn_all:
        selected = candidates
    else:
        rng = random.Random(args.seed)
        k = min(args.count, len(candidates))
        selected = rng.sample(candidates, k)

    print(f'Spawne {len(selected)}/{len(candidates)} Hotspot(s) in {cfg["world_name"]}:')
    failed = False
    for idx, cand in enumerate(selected, start=1):
        r, c = cand['cell']
        entity_name = f'pv_hotspot_r{r}_c{c}_{idx}'
        ok = spawn_hotspot(cfg['world_name'], entity_name, cand)
        failed |= not ok
        status = 'OK' if ok else 'FEHLER'
        print(f'  [{status}] Panel [{r},{c}] -> xyz=({cand["x"]}, {cand["y"]}, {cand["z"]}) | name={entity_name}')
    if failed:
        sys.exit(1)


if __name__ == '__main__':
    main()
