"""Check both Gazebo worlds and hotspot placement without a running simulator."""

from pathlib import Path
import runpy
import subprocess
import sys
from xml.etree import ElementTree

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'scripts' / 'spawn_random_hotspots.py'
SPAWN = runpy.run_path(str(SCRIPT))


@pytest.mark.parametrize('house,count', [('house_01', 10), ('house_02', 12)])
def test_candidates(house, count):
    """Check that the configured world and unique panel cells match the SDF."""
    cfg = yaml.safe_load((ROOT / 'config' / 'hotspot_candidates.yaml').read_text())[house]
    world = ElementTree.parse(ROOT / 'worlds' / f'{house}.sdf').find('world')
    assert world.get('name') == cfg['world_name']
    assert f'model://{house}' in [uri.text for uri in world.findall('include/uri')]
    candidates = SPAWN['build_candidates'](cfg)
    assert len(candidates) == len({point['cell'] for point in candidates}) == count
    assert not {tuple(cell) for cell in cfg['exclude']} & {p['cell'] for p in candidates}


def test_seed_and_service(monkeypatch):
    """Ensure reproducible requests and fail on a rejected Gazebo creation."""
    requests = []

    def service(cmd, **kwargs):
        """Capture the requested Gazebo entity without starting a simulation."""
        requests.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, stdout='data: true')

    monkeypatch.setattr(subprocess, 'run', service)
    monkeypatch.setattr(sys, 'argv', [str(SCRIPT), '--house', 'house_02',
                                     '--seed', '42', '--count', '2'])
    SPAWN['main']()
    SPAWN['main']()
    assert len(requests) == 4 and requests[:2] == requests[2:]
    assert requests[0] != requests[1]
    assert all('/world/house_02_world/create' in cmd for cmd in requests)

    def rejected(cmd, **kwargs):
        """Simulate a rejected Gazebo creation request."""
        return subprocess.CompletedProcess(cmd, 0, stdout='data: false')

    monkeypatch.setattr(subprocess, 'run', rejected)
    with pytest.raises(SystemExit) as exc:
        SPAWN['main']()
    assert exc.value.code == 1


@pytest.mark.parametrize('count', ['-1', '11'])
def test_invalid_count(monkeypatch, count):
    """Reject invalid requests before contacting Gazebo."""
    monkeypatch.setattr(sys, 'argv', [str(SCRIPT), '--count', count, '--check-world',
                                     'house_01_world'])
    with pytest.raises(SystemExit) as exc:
        SPAWN['main']()
    assert exc.value.code == 2
