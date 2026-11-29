"""BatteryMonitorNode reads the service's state file: message mapping, staleness and diagnostics."""

import math

import pytest
import rclpy
from ina260_battery_monitor import battery_monitor_node as node_module
from ina260_battery_monitor import state_file
from sensor_msgs.msg import BatteryState


def make_state(**over):
    import time
    state = {'version': state_file.SCHEMA_VERSION, 'seq': 1, 'monotonic_ns': time.monotonic_ns(), 'wall_time': time.time(),
             'sensor_ok': True, 'error': None, 'sensor_errors': 0, 'voltage': 11.1, 'current': -1.0, 'power': -11.1,
             'charge_ah': 1.2, 'capacity_ah': 2.55, 'design_capacity_ah': 2.55, 'percentage': 1.2 / 2.55,
             'power_supply_status': BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,
             'power_supply_health': BatteryState.POWER_SUPPLY_HEALTH_GOOD,
             'power_supply_technology': BatteryState.POWER_SUPPLY_TECHNOLOGY_LION, 'present': True, 'serial_number': 'S1',
             'location': 'base', 'smoothed_current_a': -1.0, 'time_to_full_s': None, 'time_to_empty_s': 4320.0}
    state.update(over)
    return state


@pytest.fixture
def path(tmp_path):
    return str(tmp_path / 'state.json')


@pytest.fixture
def node(path):
    n = node_module.BatteryMonitorNode(parameter_overrides=[rclpy.parameter.Parameter('state_source_path', value=path)])
    n.published, n.diagnostics = [], []
    n._publisher.publish = n.published.append
    n._diagnostics_pub.publish = n.diagnostics.append
    yield n
    n.destroy_node()


def status_of(node):
    return node.diagnostics[-1].status[0]


class TestBatteryState:

    def test_a_fresh_state_becomes_a_battery_state_message(self, node, path):
        state_file.write_state(path, make_state())
        node._on_timer()
        msg = node.published[0]
        assert msg.voltage == pytest.approx(11.1) and msg.current == pytest.approx(-1.0)
        assert msg.percentage == pytest.approx(1.2 / 2.55)
        assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        assert msg.power_supply_technology == BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        assert (msg.present, msg.serial_number, msg.location, msg.header.frame_id) == (True, 'S1', 'base', 'base_link')
        assert math.isnan(msg.temperature) and msg.design_capacity == pytest.approx(2.55)

    def test_each_service_sample_is_published_once(self, node, path):
        state_file.write_state(path, make_state(seq=7))
        node._on_timer()
        node._on_timer()
        assert len(node.published) == 1
        state_file.write_state(path, make_state(seq=8))
        node._on_timer()
        assert len(node.published) == 2


class TestStale:

    def test_a_missing_file_publishes_nothing_and_says_the_service_is_not_running(self, node):
        node._on_timer()
        assert node.published == []
        assert status_of(node).level == node_module.DiagnosticStatus.ERROR
        assert 'not running' in status_of(node).message

    def test_an_old_state_publishes_nothing_and_says_it_stopped_updating(self, node, path):
        state_file.write_state(path, make_state(monotonic_ns=1))              # written long ago
        node._on_timer()
        assert node.published == []
        assert 'stopped updating' in status_of(node).message

    def test_a_failed_sensor_read_publishes_nothing_and_reports_the_error(self, node, path):
        state_file.write_state(path, make_state(sensor_ok=False, error='I2C read failed'))
        node._on_timer()
        assert node.published == []
        assert 'I2C read failed' in status_of(node).message

    def test_publishing_resumes_when_the_service_comes_back(self, node, path):
        node._on_timer()
        state_file.write_state(path, make_state())
        node._on_timer()
        assert len(node.published) == 1


class TestDiagnostics:

    def test_discharging_reports_time_to_empty(self, node, path):
        state_file.write_state(path, make_state())
        node._on_timer()
        keys = {kv.key for kv in status_of(node).values}
        assert 'time_to_empty_sec' in keys and 'time_to_full_sec' not in keys
        assert status_of(node).level == node_module.DiagnosticStatus.OK
        assert status_of(node).name == 'battery: ina260'

    def test_charging_reports_time_to_full(self, node, path):
        state_file.write_state(path, make_state(time_to_full_s=1800.0, time_to_empty_s=None, current=1.0,
                                                power_supply_status=BatteryState.POWER_SUPPLY_STATUS_CHARGING))
        node._on_timer()
        keys = {kv.key for kv in status_of(node).values}
        assert 'time_to_full_sec' in keys and 'time_to_empty_sec' not in keys

    def test_idle_reports_no_eta(self, node, path):
        state_file.write_state(path, make_state(time_to_full_s=None, time_to_empty_s=None))
        node._on_timer()
        assert 'idle' in status_of(node).message.lower()

    def test_a_dead_pack_is_an_error(self, node, path):
        state_file.write_state(path, make_state(power_supply_health=BatteryState.POWER_SUPPLY_HEALTH_DEAD))
        node._on_timer()
        assert status_of(node).level == node_module.DiagnosticStatus.ERROR

    def test_publish_diagnostics_false_skips_the_topic(self, path):
        n = node_module.BatteryMonitorNode(parameter_overrides=[
            rclpy.parameter.Parameter('state_source_path', value=path),
            rclpy.parameter.Parameter('publish_diagnostics', value=False)])
        try:
            assert not hasattr(n, '_diagnostics_pub')
            n._on_timer()                                                       # must not raise
        finally:
            n.destroy_node()
