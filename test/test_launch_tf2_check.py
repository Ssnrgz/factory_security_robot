"""The patrol launch must warn about a tf2 that still has the waitForTransform deadlock."""

import importlib.util
from pathlib import Path

LAUNCH = Path(__file__).resolve().parent.parent / 'launch' / 'patrol.launch.py'


def _load():
    spec = importlib.util.spec_from_file_location('patrol_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_parse_version():
    m = _load()
    assert m.parse_version('0.25.23') == (0, 25, 23)
    assert m.parse_version(' 1.2.3\n') == (1, 2, 3)
    assert m.parse_version('0.25') is None
    assert m.parse_version(None) is None


def test_deadlocked_versions_are_flagged():
    m = _load()
    assert m.parse_version('0.25.23') < m.TF2_MIN_VERSION
    assert not m.parse_version('0.25.24') < m.TF2_MIN_VERSION
    assert not m.parse_version('0.31.0') < m.TF2_MIN_VERSION


def test_warns_only_for_old_tf2(monkeypatch):
    m = _load()
    monkeypatch.setattr(m, 'installed_version', lambda p: (0, 25, 23) if p == 'tf2' else (0, 25, 24))
    msgs = m.tf2_warnings()
    assert len(msgs) == 1
    monkeypatch.setattr(m, 'installed_version', lambda p: None)
    assert m.tf2_warnings() == []
