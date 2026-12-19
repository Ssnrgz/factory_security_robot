"""Check that every asset the Gazebo worlds reference can be found.

Gazebo only logs a missing mesh and carries on; a shelf without its collision
mesh is invisible to the LiDAR. Relative file://models/... URIs resolved only
through the launch file's search paths (plain gzserver could not find them),
so the worlds use model:// URIs.
"""

import os
import re
from pathlib import Path

import pytest

WORLDS = Path(__file__).resolve().parent.parent / 'worlds'
URI = re.compile(r'<uri>\s*([^<\s]+)\s*</uri>')


def _model_dirs():
    dirs = [Path(p) for p in os.environ.get('GAZEBO_MODEL_PATH', '').split(':') if p]
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(Path(get_package_share_directory(
            'aws_robomaker_small_warehouse_world')) / 'models')
    except Exception:
        pass
    dirs.append(Path('/usr/share/gazebo-11/models'))
    return [d for d in dirs if d.is_dir()]


def _uris(world):
    return set(URI.findall(world.read_text()))


@pytest.mark.parametrize('world', sorted(WORLDS.glob('*.world')), ids=lambda p: p.name)
def test_no_relative_file_uris(world):
    bad = sorted(u for u in _uris(world) if u.startswith('file://') and
                 not u.startswith('file://media/'))
    assert not bad, f'use model:// URIs instead of: {bad[:3]}'


@pytest.mark.parametrize('world', sorted(WORLDS.glob('*.world')), ids=lambda p: p.name)
def test_model_uris_resolve(world):
    model_uris = sorted(u for u in _uris(world) if u.startswith('model://'))
    if not model_uris:
        return
    dirs = _model_dirs()
    if not any((d / 'aws_robomaker_warehouse_GroundB_01').is_dir() for d in dirs):
        pytest.skip('aws_robomaker_small_warehouse_world is not installed')
    missing = [u for u in model_uris
               if not any((d / u[len('model://'):]).exists() for d in dirs)]
    assert not missing, f'{len(missing)} unresolved, e.g. {missing[:3]}'
