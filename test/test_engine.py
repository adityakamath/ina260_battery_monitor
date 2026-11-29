"""BatteryEngine: the battery model without ROS (status, health, polarity, ETA, persistence)."""

import pytest
from ina260_battery_monitor import engine as eng
from ina260_battery_monitor.engine import BatteryConfig, BatteryEngine


@pytest.fixture
def make(tmp_path):
    def build(**over):
        values = dict(state_file_path=str(tmp_path / 'state.yaml'), state_save_interval_s=1e9)
        values.update(over)
        return BatteryEngine(BatteryConfig.from_mapping(values))
    return build


class TestStatus:

    def test_idle_current_is_not_charging(self, make):
        assert make().status(0.0) == eng.STATUS_NOT_CHARGING

    def test_positive_current_is_charging(self, make):
        assert make().status(1.0) == eng.STATUS_CHARGING

    def test_negative_current_is_discharging(self, make):
        assert make().status(-1.0) == eng.STATUS_DISCHARGING

    def test_idle_at_full_charge_is_full(self, make):
        e = make()
        e.seed(voltage=4.20 * e.config.cell_count)
        assert e.status(0.0) == eng.STATUS_FULL


class TestHealth:

    def test_normal_voltage_is_good(self, make):
        e = make()
        assert e.health(3.80 * e.config.cell_count) == eng.HEALTH_GOOD

    def test_below_cutoff_is_dead(self, make):
        e = make()
        assert e.health(2.5 * e.config.cell_count) == eng.HEALTH_DEAD

    def test_above_cutoff_is_overvoltage(self, make):
        e = make()
        assert e.health(4.5 * e.config.cell_count) == eng.HEALTH_OVERVOLTAGE


class TestStep:

    def test_the_first_reading_seeds_the_charge_from_the_resting_voltage(self, make):
        snap = make().step(3.7 * 3, 0.0, now=0.0)
        assert 0.3 < snap['percentage'] < 0.8
        assert snap['capacity_ah'] == snap['design_capacity_ah'] == 2.55

    def test_charge_is_integrated_from_the_current(self, make):
        e = make()
        first = e.step(11.1, -1.0, now=0.0)['charge_ah']
        later = e.step(11.1, -1.0, now=1800.0)['charge_ah']            # half an hour at 1 A out
        assert first - later == pytest.approx(0.5, abs=1e-6)

    def test_polarity_inverted_flips_the_sign_of_the_current(self, make):
        assert make(current_polarity_inverted=True).step(11.1, 0.5, now=0.0)['current'] == pytest.approx(-0.5)
        assert make().step(11.1, 0.5, now=0.0)['current'] == pytest.approx(0.5)

    def test_the_snapshot_carries_what_the_ros_message_needs(self, make):
        snap = make(serial_number='X1', location='base', chemistry='LIPO').step(11.1, 1.0, now=0.0)
        assert snap['power_supply_status'] == eng.STATUS_CHARGING
        assert snap['power_supply_technology'] == 3
        assert (snap['serial_number'], snap['location'], snap['present']) == ('X1', 'base', True)

    def test_eta_is_time_to_full_when_charging_and_to_empty_when_discharging_and_none_when_idle(self, make):
        charging = make().step(11.1, 1.0, now=0.0)
        assert charging['time_to_full_s'] is not None and charging['time_to_empty_s'] is None
        discharging = make().step(11.1, -1.0, now=0.0)
        assert discharging['time_to_empty_s'] is not None and discharging['time_to_full_s'] is None
        idle = make().step(11.1, 0.0, now=0.0)
        assert idle['time_to_full_s'] is None and idle['time_to_empty_s'] is None


class TestPersistence:

    def test_the_charge_survives_a_restart(self, make, tmp_path):
        first = make(state_save_interval_s=0.0)
        first.step(11.1, -1.0, now=0.0)
        saved = first.step(11.1, -1.0, now=3600.0)['charge_ah']
        first.save_state()
        second = make()
        assert second.step(11.1, 0.0, now=0.0)['charge_ah'] == pytest.approx(saved, abs=1e-6)

    def test_saving_before_any_reading_writes_nothing(self, make, tmp_path):
        make().save_state()
        assert not (tmp_path / 'state.yaml').exists()


class TestConfig:

    def test_unknown_keys_are_ignored_and_a_bad_chemistry_is_refused(self):
        assert BatteryConfig.from_mapping({'cell_count': 4, 'i2c_bus': 1, 'sensor': 'ina260'}).cell_count == 4
        with pytest.raises(ValueError):
            BatteryConfig.from_mapping({'chemistry': 'NIMH'})
