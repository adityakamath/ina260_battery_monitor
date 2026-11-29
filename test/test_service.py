"""The battery service: config loading, the sampling cycle, history, sensor errors and the command line."""

import json
import threading

import pytest
import yaml
from ina260_battery_monitor import service as svc
from ina260_battery_monitor import state_file
from ina260_battery_monitor.ina260_sensor import INA260Error


class FlakySensor(svc.MockSensor):
    def __init__(self):
        super().__init__(11.1, -1.0)
        self.fail = False

    def read(self):
        if self.fail:
            raise INA260Error('simulated I2C failure')
        return super().read()


@pytest.fixture
def make(tmp_path):
    def build(sensor=None, **settings):
        config, st = svc.load_settings([])
        config.state_file_path = str(tmp_path / 'charge.yaml')
        values = dict(state_output_path=str(tmp_path / 'state.json'), history_log_path=str(tmp_path / 'history.csv'),
                      sample_rate_hz=200.0)
        values.update(settings)
        for key, value in values.items():
            setattr(st, key, value)
        return svc.BatteryService(config, st, sensor or svc.MockSensor(11.1, -1.0)), tmp_path
    return build


def write_yaml(path, document):
    path.write_text(yaml.safe_dump(document))
    return str(path)


class TestLoadSettings:

    def test_later_files_win_and_the_legacy_node_section_still_supplies_pack_keys(self, tmp_path):
        base = write_yaml(tmp_path / 'a.yaml', {
            '/**/battery_monitor_node': {'ros__parameters': {'cell_count': 4, 'design_capacity_ah': 5.0}},
            '/**/battery_service': {'ros__parameters': {'cell_count': 3, 'sample_rate_hz': 10.0, 'i2c_address': 0x41}}})
        over = write_yaml(tmp_path / 'b.yaml', {'/**/battery_service': {'ros__parameters': {'sample_rate_hz': 5.0}}})
        config, settings = svc.load_settings([base, over])
        assert (config.cell_count, config.design_capacity_ah) == (3, 5.0)      # service section beats the legacy one
        assert (settings.sample_rate_hz, settings.i2c_address) == (5.0, 0x41)

    def test_the_charge_state_gets_a_default_path_when_none_is_set(self):
        config, _ = svc.load_settings([])
        assert config.state_file_path.endswith('ina260-battery-monitor/state.yaml')

    def test_the_package_config_loads(self):
        config, settings = svc.load_settings(svc.default_config_paths())
        assert settings.sample_rate_hz == 20.0 and config.cell_count == 3 and config.current_polarity_inverted


class TestCycle:

    def test_a_cycle_publishes_the_state_file(self, make):
        service, tmp = make()
        state = service.cycle()
        on_disk = state_file.read_state(str(tmp / 'state.json'))
        assert on_disk['seq'] == state['seq'] == 1
        assert on_disk['sensor_ok'] is True and on_disk['voltage'] == 11.1
        assert state_file.is_fresh(on_disk, 2.0)
        assert service.cycle()['seq'] == 2

    def test_a_failed_read_keeps_the_last_values_and_marks_the_state_not_ok(self, make):
        sensor = FlakySensor()
        service, tmp = make(sensor)
        good = service.cycle()
        sensor.fail = True
        bad = service.cycle()
        assert bad['sensor_ok'] is False and 'simulated' in bad['error'] and bad['sensor_errors'] == 1
        assert bad['percentage'] == good['percentage']                        # the last values, flagged
        assert not state_file.is_fresh(state_file.read_state(str(tmp / 'state.json')), 2.0)
        sensor.fail = False
        assert service.cycle()['sensor_ok'] is True                           # and it recovers by itself

    def test_a_failed_first_read_still_publishes_a_not_ok_state(self, make):
        sensor = FlakySensor()
        sensor.fail = True
        service, tmp = make(sensor)
        state = service.cycle()
        assert state['sensor_ok'] is False and 'voltage' not in state
        assert state_file.read_state(str(tmp / 'state.json')) is not None

    def test_history_is_written_once_per_interval_and_rotated_when_large(self, make):
        service, tmp = make(history_interval_s=1e9, history_max_bytes=200)
        service.cycle()
        service.cycle()                                                        # same interval: no second line
        rows = (tmp / 'history.csv').read_text().strip().splitlines()
        assert len(rows) == 2 and rows[0].startswith('time,voltage_v')
        service._last_history = -float('inf')
        for _ in range(8):
            service._last_history = -float('inf')
            service.cycle()
        assert (tmp / 'history.csv.1').exists()                               # rotated, not grown without bound

    def test_an_unwritable_history_never_stops_the_measurement(self, make, tmp_path):
        blocker = tmp_path / 'file'
        blocker.write_text('x')
        service, tmp = make(history_log_path=str(blocker / 'history.csv'))
        assert service.cycle()['sensor_ok'] is True


class TestRun:

    def test_run_samples_at_its_rate_and_saves_the_charge_when_stopped(self, make):
        service, tmp = make(sample_rate_hz=100.0)
        service.run(threading.Event(), max_cycles=5)
        assert service.seq == 5
        assert (tmp / 'charge.yaml').exists()

    def test_a_stop_request_ends_the_loop(self, make):
        service, _ = make(sample_rate_hz=100.0)
        stop = threading.Event()
        threading.Timer(0.1, stop.set).start()
        service.run(stop)
        assert 3 <= service.seq <= 30


class TestMain:

    def test_once_prints_one_state_with_the_mock_sensor(self, tmp_path, capsys):
        code = svc.main(['--sensor', 'mock', '--once', '--output', str(tmp_path / 's.json'), '--config',
                         write_yaml(tmp_path / 'c.yaml', {'/**/battery_service': {'ros__parameters': {
                             'state_file_path': str(tmp_path / 'charge.yaml'), 'history_log_path': str(tmp_path / 'h.csv')}}})])
        assert code == 0
        assert json.loads(capsys.readouterr().out)['seq'] == 1

    def test_no_hardware_is_a_clean_exit_so_a_supervisor_does_not_respawn_it(self, tmp_path, monkeypatch):
        def missing(_settings):
            raise svc.HardwareMissing('no INA260')
        monkeypatch.setattr(svc, 'make_sensor', missing)
        assert svc.main(['--config', write_yaml(tmp_path / 'c.yaml', {})]) == 0
