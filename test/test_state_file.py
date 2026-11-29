"""The state file the service publishes and its readers parse."""

import json

import pytest
from ina260_battery_monitor import state_file


def state(**over):
    base = {'version': state_file.SCHEMA_VERSION, 'seq': 1, 'monotonic_ns': 10_000_000_000, 'sensor_ok': True}
    base.update(over)
    return base


def test_a_written_state_reads_back_and_leaves_no_temporary_file(tmp_path):
    path = str(tmp_path / 'run' / 'state.json')
    state_file.write_state(path, state(voltage=11.1))
    assert state_file.read_state(path)['voltage'] == 11.1
    assert [p.name for p in (tmp_path / 'run').iterdir()] == ['state.json']


def test_the_state_file_is_readable_by_other_users(tmp_path):
    path = tmp_path / 'state.json'
    state_file.write_state(str(path), state())
    assert path.stat().st_mode & 0o777 == 0o644


def test_missing_corrupt_and_foreign_files_read_as_none(tmp_path):
    assert state_file.read_state(str(tmp_path / 'nope.json')) is None
    bad = tmp_path / 'bad.json'
    bad.write_text('{"version": 1, "seq"')
    assert state_file.read_state(str(bad)) is None
    other = tmp_path / 'other.json'
    other.write_text(json.dumps({'version': 99}))
    assert state_file.read_state(str(other)) is None


def test_a_state_is_fresh_only_when_recent_and_the_sensor_worked():
    now = 10_500_000_000                       # 0.5 s after the state was written
    assert state_file.is_fresh(state(), 2.0, now)
    assert not state_file.is_fresh(state(), 0.1, now)                       # too old
    assert not state_file.is_fresh(state(sensor_ok=False), 2.0, now)        # last read failed
    assert not state_file.is_fresh(None, 2.0, now)
    assert state_file.age_s(state(), now) == pytest.approx(0.5)
    assert state_file.age_s({}, now) == float('inf')


def test_the_path_can_be_set_by_the_environment(monkeypatch):
    monkeypatch.setenv(state_file.ENV_PATH, '/tmp/somewhere/state.json')
    assert state_file.default_path() == '/tmp/somewhere/state.json'
