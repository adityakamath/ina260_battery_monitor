"""The battery model, without ROS: one INA260 reading in, a full battery state out.

``BatteryEngine`` is what ``service.py`` runs continuously. It holds the coulomb counter (with its rest-triggered OCV
recalibration and persistence), the ETA smoothing, and the status/health/technology decisions that used to live in the
ROS node. Nothing here imports rclpy, so the service can run as a plain systemd unit and tests need no ROS.

The numeric codes for status, health and technology are those of ``sensor_msgs/BatteryState``, so the ROS node can copy
them straight into a message.
"""

import time
from dataclasses import dataclass, fields
from typing import Optional

from ina260_battery_monitor.battery_eta import BatteryETA
from ina260_battery_monitor.coulomb_counter import CoulombCounter

# sensor_msgs/BatteryState constants
STATUS_UNKNOWN, STATUS_CHARGING, STATUS_DISCHARGING, STATUS_NOT_CHARGING, STATUS_FULL = 0, 1, 2, 3, 4
HEALTH_UNKNOWN, HEALTH_GOOD, HEALTH_OVERHEAT, HEALTH_DEAD, HEALTH_OVERVOLTAGE = 0, 1, 2, 3, 4
TECHNOLOGY_BY_NAME = {'LIPO': 3, 'LION': 2}


@dataclass
class BatteryConfig:
    """Pack model, thresholds and persistence; the field names are the YAML keys."""

    chemistry: str = 'LION'
    cell_count: int = 3
    design_capacity_ah: float = 2.55
    voltage_min_per_cell: float = 3.0
    voltage_max_per_cell: float = 4.2
    current_polarity_inverted: bool = False
    idle_current_threshold_a: float = 0.05
    rest_current_threshold_a: float = 0.05
    rest_settle_s: float = 60.0
    state_file_path: str = ''
    state_save_interval_s: float = 90.0
    state_max_stale_s: float = 3600.0
    eta_current_ema_alpha: float = 0.01
    serial_number: str = ''
    location: str = ''

    @classmethod
    def from_mapping(cls, values):
        """Build from a dict, ignoring keys that are not pack-model keys."""
        known = {f.name for f in fields(cls)}
        config = cls(**{k: v for k, v in values.items() if k in known})
        if config.chemistry not in TECHNOLOGY_BY_NAME:
            raise ValueError(f'chemistry {config.chemistry!r} not supported, must be one of {sorted(TECHNOLOGY_BY_NAME)}')
        return config


class BatteryEngine:

    def __init__(self, config: BatteryConfig):
        self.config = config
        self._counter = CoulombCounter(
            design_capacity_ah=config.design_capacity_ah, cell_count=config.cell_count, chemistry=config.chemistry,
            rest_current_threshold_a=config.rest_current_threshold_a, rest_settle_s=config.rest_settle_s,
            state_path=config.state_file_path, state_max_stale_s=config.state_max_stale_s)
        self._eta = BatteryETA(idle_current_threshold_a=config.idle_current_threshold_a,
                               current_ema_alpha=config.eta_current_ema_alpha)
        self._last_read: Optional[float] = None
        self._last_save = time.monotonic()
        self._last_snapshot: Optional[dict] = None

    @property
    def last_snapshot(self):
        """The most recent snapshot, or None before the first reading."""
        return self._last_snapshot

    def step(self, voltage: float, current: float, now: Optional[float] = None) -> dict:
        """Fold one reading (volts, amps as the sensor sees them) into the model. Returns the battery state."""
        now = time.monotonic() if now is None else now
        if self.config.current_polarity_inverted:
            current = -current
        dt_s = 0.0 if self._last_read is None else max(0.0, now - self._last_read)
        self._last_read = now

        self._counter.update(voltage, current, dt_s)
        self._eta.update(current)
        if self.config.state_file_path and now - self._last_save >= self.config.state_save_interval_s:
            self._counter.save_state()
            self._last_save = now

        time_to_full, time_to_empty = self._eta.estimate(self._counter.charge_ah, self.config.design_capacity_ah)
        self._last_snapshot = {
            'voltage': voltage, 'current': current, 'power': voltage * current,
            'charge_ah': self._counter.charge_ah, 'capacity_ah': self.config.design_capacity_ah,
            'design_capacity_ah': self.config.design_capacity_ah, 'percentage': self._counter.percentage,
            'power_supply_status': self.status(current), 'power_supply_health': self.health(voltage),
            'power_supply_technology': TECHNOLOGY_BY_NAME[self.config.chemistry], 'present': True,
            'cell_count': self.config.cell_count, 'chemistry': self.config.chemistry,
            'serial_number': self.config.serial_number, 'location': self.config.location,
            'smoothed_current_a': self._eta.smoothed_current_a,
            'time_to_full_s': time_to_full, 'time_to_empty_s': time_to_empty,
        }
        return self._last_snapshot

    def status(self, current: float) -> int:
        if abs(current) <= self.config.idle_current_threshold_a:
            return STATUS_FULL if self._counter.percentage >= 0.99 else STATUS_NOT_CHARGING
        return STATUS_CHARGING if current > 0 else STATUS_DISCHARGING

    def health(self, voltage: float) -> int:
        cell_voltage = voltage / self.config.cell_count
        if cell_voltage < self.config.voltage_min_per_cell:
            return HEALTH_DEAD
        if cell_voltage > self.config.voltage_max_per_cell:
            return HEALTH_OVERVOLTAGE
        return HEALTH_GOOD

    def seed(self, voltage: float) -> None:
        """Seed the charge from the saved state, or from the resting voltage when there is none (see CoulombCounter)."""
        self._counter.seed(voltage)

    def save_state(self) -> None:
        if self.config.state_file_path and self._last_read is not None:
            self._counter.save_state()
