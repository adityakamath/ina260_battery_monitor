"""The battery model, without ROS: one INA260 reading in, a full battery state out.

``BatteryEngine`` is what ``service.py`` runs continuously. It holds the coulomb counter (with its rest-triggered OCV
recalibration and persistence), the ETA smoothing, and the status/health/technology decisions that used to live in the
ROS node. Nothing here imports rclpy, so the service can run as a plain systemd unit and tests need no ROS.

The numeric codes for status, health and technology are those of ``sensor_msgs/BatteryState``, so the ROS node can copy
them straight into a message.

Sections: per-cell OCV tables, the coulomb counter, the ETA smoother, then the engine that combines them.
"""

import os
import tempfile
import time
from dataclasses import dataclass, fields
from typing import Optional

import yaml


# ----------------------------------------------------------------------------
# Open-circuit-voltage (OCV) to state-of-charge tables
#
# Per-cell open-circuit-voltage (OCV) to state-of-charge lookup tables.
#
# Generic curves for common RC/robotics chemistries, not characterized against any
# specific pack. They're only used to seed and periodically re-anchor the coulomb
# counter while the pack is at rest (see the coulomb counter below) - accurate enough for
# that, but replace with a real discharge-test curve for your pack if drift correction
# turns out to matter more precisely.
# ----------------------------------------------------------------------------

# Each table is a list of (voltage_per_cell, state_of_charge) pairs, ascending by voltage.
OCV_TABLES = {
    'LIPO': [
        (3.00, 0.00),
        (3.30, 0.02),
        (3.50, 0.05),
        (3.60, 0.10),
        (3.70, 0.20),
        (3.75, 0.30),
        (3.80, 0.40),
        (3.85, 0.50),
        (3.90, 0.60),
        (3.95, 0.70),
        (4.00, 0.80),
        (4.10, 0.90),
        (4.20, 1.00),
    ],
    'LION': [
        (2.80, 0.00),
        (3.20, 0.05),
        (3.45, 0.10),
        (3.55, 0.20),
        (3.62, 0.30),
        (3.68, 0.40),
        (3.74, 0.50),
        (3.80, 0.60),
        (3.87, 0.70),
        (3.95, 0.80),
        (4.05, 0.90),
        (4.20, 1.00),
    ],
}


def voltage_to_soc(pack_voltage: float, cell_count: int, chemistry: str) -> float:
    """Map a resting pack voltage to a 0-1 state-of-charge estimate via linear interpolation."""
    table = OCV_TABLES[chemistry]
    cell_voltage = pack_voltage / cell_count

    if cell_voltage <= table[0][0]:
        return table[0][1]
    if cell_voltage >= table[-1][0]:
        return table[-1][1]

    for (v_lo, soc_lo), (v_hi, soc_hi) in zip(table, table[1:]):
        if v_lo <= cell_voltage <= v_hi:
            fraction = (cell_voltage - v_lo) / (v_hi - v_lo)
            return soc_lo + fraction * (soc_hi - soc_lo)

    raise AssertionError('unreachable - table bounds checked above')


# ----------------------------------------------------------------------------
# Coulomb counter
#
# Software coulomb counting with rest-triggered OCV recalibration and disk persistence.
#
# Plain current-integration coulomb counting drifts without bound - ADC offset error and
# timer jitter accumulate forever with nothing to correct them. This counter bounds that
# drift the same way real fuel-gauge ICs do it cheaply: keep integrating current for the
# continuous estimate, but whenever the pack has been at rest (near-zero current) for
# `rest_settle_s`, snap the accumulator back to what the open-circuit-voltage curve says.
# That's a good tradeoff for a mobile-robot gauge without characterizing the pack's
# internal resistance for a full equivalent-circuit model (see README's "Future work").
#
# Known limitation: "near-zero net current" isn't proof the pack is truly at rest if the
# INA260 sits between the battery and a Y-split (charge port + load) - a charger and a load
# current can cancel to a near-zero net reading while both are actually flowing, in which
# case the terminal voltage isn't the true open-circuit voltage this relies on. There's no
# way to tell that apart from genuine rest using a single net-current sensor at that
# location (see README's "Limitations").
# ----------------------------------------------------------------------------

class CoulombCounter:

    def __init__(
        self,
        design_capacity_ah: float,
        cell_count: int,
        chemistry: str,
        rest_current_threshold_a: float,
        rest_settle_s: float,
        state_path: str,
        state_max_stale_s: float,
    ):
        self._design_capacity_ah = design_capacity_ah
        self._cell_count = cell_count
        self._chemistry = chemistry
        self._rest_current_threshold_a = rest_current_threshold_a
        self._rest_settle_s = rest_settle_s
        self._state_path = state_path
        self._state_max_stale_s = state_max_stale_s

        self._charge_ah = 0.0
        self._rest_since_monotonic = None
        self._seeded = False

    @property
    def charge_ah(self) -> float:
        return self._charge_ah

    @property
    def percentage(self) -> float:
        return max(0.0, min(1.0, self._charge_ah / self._design_capacity_ah))

    def seed(self, voltage: float) -> None:
        """Seed the counter from persisted state if fresh enough, else from resting OCV."""
        loaded = self._load_state()
        if loaded is not None:
            self._charge_ah = loaded
        else:
            self._charge_ah = self._design_capacity_ah * voltage_to_soc(
                voltage, self._cell_count, self._chemistry
            )
        self._seeded = True

    def update(self, voltage: float, current: float, dt_s: float) -> None:
        if not self._seeded:
            self.seed(voltage)
            return

        self._charge_ah += current * dt_s / 3600.0
        self._charge_ah = max(0.0, min(self._design_capacity_ah, self._charge_ah))

        now = time.monotonic()
        if abs(current) <= self._rest_current_threshold_a:
            if self._rest_since_monotonic is None:
                self._rest_since_monotonic = now
            elif now - self._rest_since_monotonic >= self._rest_settle_s:
                self._charge_ah = self._design_capacity_ah * voltage_to_soc(
                    voltage, self._cell_count, self._chemistry
                )
        else:
            self._rest_since_monotonic = None

    def save_state(self) -> None:
        """Atomically write charge + wall-clock timestamp so a restart can resume from it."""
        os.makedirs(os.path.dirname(self._state_path), exist_ok=True)
        state = {'charge_ah': self._charge_ah, 'timestamp': time.time()}

        fd, tmp_path = tempfile.mkstemp(
            dir=os.path.dirname(self._state_path), prefix='.state-', suffix='.yaml'
        )
        try:
            with os.fdopen(fd, 'w') as f:
                yaml.safe_dump(state, f)
            os.replace(tmp_path, self._state_path)
        except BaseException:
            os.unlink(tmp_path)
            raise

    def _load_state(self):
        try:
            with open(self._state_path) as f:
                state = yaml.safe_load(f)
        except (FileNotFoundError, yaml.YAMLError):
            return None

        if not isinstance(state, dict) or 'charge_ah' not in state or 'timestamp' not in state:
            return None

        age_s = time.time() - state['timestamp']
        if age_s < 0 or age_s > self._state_max_stale_s:
            return None

        return max(0.0, min(self._design_capacity_ah, float(state['charge_ah'])))


# ----------------------------------------------------------------------------
# Time-to-full / time-to-empty
#
# EMA-smoothed current -> time-to-full / time-to-empty estimate.
#
# Raw instantaneous current is noisy (motor draw spikes, I2C read jitter), so dividing
# charge_ah directly by a single reading would jitter the ETA wildly between publishes.
# Smoothing current with an EMA first gives a stable-enough estimate for a spoken or
# dashboard figure without needing a full internal-resistance load model.
# ----------------------------------------------------------------------------

class BatteryETA:

    def __init__(self, idle_current_threshold_a: float, current_ema_alpha: float):
        self._idle_current_threshold_a = idle_current_threshold_a
        self._current_ema_alpha = current_ema_alpha
        self._smoothed_current_a = None

    @property
    def smoothed_current_a(self):
        return self._smoothed_current_a

    def update(self, current_a: float) -> None:
        """Fold one new current reading into the running EMA."""
        if self._smoothed_current_a is None:
            self._smoothed_current_a = current_a
        else:
            self._smoothed_current_a += (
                self._current_ema_alpha * (current_a - self._smoothed_current_a)
            )

    def estimate(self, charge_ah: float, design_capacity_ah: float):
        """Return (time_to_full_s, time_to_empty_s); the other is None in each case.

        Both are None while no reading has been smoothed yet, or the smoothed current
        is within the idle threshold - there is no meaningful rate to extrapolate from.
        """
        current = self._smoothed_current_a
        if current is None or abs(current) <= self._idle_current_threshold_a:
            return None, None

        if current > 0:
            remaining_ah = max(0.0, design_capacity_ah - charge_ah)
            return remaining_ah / current * 3600.0, None

        return None, charge_ah / abs(current) * 3600.0


# ----------------------------------------------------------------------------
# The engine
# ----------------------------------------------------------------------------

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
