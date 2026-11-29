"""Continuous battery measurement as a plain process (a systemd service), independent of ROS and of the robot's launch.

It samples the INA260, runs the battery model (``engine.py``) and publishes the result as a small JSON file
(``state_file.py``) that the ROS node, ``ina260_battery_status`` and anything else can read. Because it runs whether or
not the robot stack does, charge keeps being integrated across launches and while charging with ROS off, and the battery
level can be read with the stack down.

It only reports. It never shuts the machine down or acts on a low battery.

    python3 -m ina260_battery_monitor.service --config battery.yaml [--config overrides.yaml]
    python3 -m ina260_battery_monitor.service --sensor mock --once       # no hardware: one cycle, print the state
"""

import argparse
import csv
import glob
import json
import logging
import os
import signal
import sys
import threading
import time
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Optional

import yaml

from ina260_battery_monitor import state_file
from ina260_battery_monitor.engine import BatteryConfig, BatteryEngine

LOG = logging.getLogger('ina260_battery_service')
_NAME = 'ina260-battery-monitor'
_PACK_SECTION, _SERVICE_SECTION = 'battery_monitor_node', 'battery_service'   # legacy section first, service section wins


@dataclass
class ServiceSettings:
    """Service-only settings (``battery_service`` section of the YAML)."""

    sensor: str = 'ina260'            # `ina260` (I2C) or `mock` (tests, sim, no hardware)
    i2c_bus: int = 1
    i2c_address: int = 0x40
    sample_rate_hz: float = 20.0
    state_output_path: str = ''       # empty: state_file.default_path()
    history_log_path: str = ''        # empty: history.csv next to the saved charge state
    history_interval_s: float = 10.0
    history_max_bytes: int = 5_000_000
    mock_voltage: float = 11.1
    mock_current: float = -1.0

    @classmethod
    def from_mapping(cls, values):
        known = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in values.items() if k in known})


def _section(document, name):
    """The ros__parameters of *name* (``name`` or ``/**/name``) in a parsed params file."""
    for key in (name, f'/**/{name}', f'/{name}'):
        block = (document or {}).get(key)
        if isinstance(block, dict):
            return dict(block.get('ros__parameters') or {})
    return {}


def load_settings(paths):
    """Merge params files (later wins) into ``(BatteryConfig, ServiceSettings)``.

    The legacy ``battery_monitor_node`` section still supplies pack-model keys, so an older overrides file keeps working;
    ``battery_service`` takes precedence.
    """
    merged = {}
    for path in paths:
        with open(os.path.expanduser(path)) as handle:
            document = yaml.safe_load(handle) or {}
        merged.update(_section(document, _PACK_SECTION))
        merged.update(_section(document, _SERVICE_SECTION))
    config = BatteryConfig.from_mapping(merged)
    settings = ServiceSettings.from_mapping(merged)
    if not config.state_file_path:
        config.state_file_path = default_charge_state_path()
    config.state_file_path = os.path.expanduser(config.state_file_path)
    return config, settings


def default_charge_state_path() -> str:
    """The persisted charge: the unit's StateDirectory when it exists, else the user's state directory."""
    system = f'/var/lib/{_NAME}'
    if os.path.isdir(system) and os.access(system, os.W_OK):
        return os.path.join(system, 'state.yaml')
    base = os.environ.get('XDG_STATE_HOME') or os.path.join(os.path.expanduser('~'), '.local', 'state')
    return os.path.join(base, _NAME, 'state.yaml')


def default_config_paths():
    """$INA260_BATTERY_CONFIG (os.pathsep list), else /etc/ina260-battery-monitor/*.yaml, else the package's own file."""
    if os.environ.get('INA260_BATTERY_CONFIG'):
        return [p for p in os.environ['INA260_BATTERY_CONFIG'].split(os.pathsep) if p]
    etc = sorted(glob.glob(f'/etc/{_NAME}/*.yaml'))
    if etc:
        return etc
    own = Path(__file__).resolve().parent.parent / 'config' / 'battery.yaml'
    return [str(own)] if own.exists() else []


class MockSensor:
    """A sensor that returns fixed readings: for tests, the sim and machines without an INA260."""

    def __init__(self, voltage=11.1, current=-1.0):
        self.voltage, self.current = voltage, current

    def check_identity(self):
        pass

    def read(self):
        return self.voltage, self.current, self.voltage * self.current

    def close(self):
        pass


class HardwareMissing(RuntimeError):
    pass


def make_sensor(settings):
    if settings.sensor == 'mock':
        return MockSensor(settings.mock_voltage, settings.mock_current)
    from ina260_battery_monitor.ina260_sensor import INA260Error, INA260Sensor
    try:
        sensor = INA260Sensor(bus_number=settings.i2c_bus, address=settings.i2c_address)
        sensor.check_identity()
    except (INA260Error, OSError) as exc:
        raise HardwareMissing(f'no INA260 on I2C bus {settings.i2c_bus} address 0x{settings.i2c_address:02X}: {exc}') from exc
    return sensor


class BatteryService:

    def __init__(self, config: BatteryConfig, settings: ServiceSettings, sensor, clock=time.monotonic):
        self.config, self.settings, self.sensor, self._clock = config, settings, sensor, clock
        self.engine = BatteryEngine(config)
        self.output = os.path.expanduser(settings.state_output_path) or state_file.default_path()
        self.history = os.path.expanduser(settings.history_log_path) or os.path.join(
            os.path.dirname(config.state_file_path), 'history.csv')
        self.seq = 0
        self.sensor_errors = 0
        self._last_good: Optional[dict] = None
        self._last_history = -float('inf')

    def cycle(self) -> dict:
        """One sample: read, update the model, publish the state file, log history now and then. Returns the state."""
        from ina260_battery_monitor.ina260_sensor import INA260Error
        error = None
        try:
            voltage, current, _power = self.sensor.read()
            self._last_good = self.engine.step(voltage, current, self._clock())
        except INA260Error as exc:
            self.sensor_errors += 1
            error = str(exc)
        self.seq += 1
        state = {'version': state_file.SCHEMA_VERSION, 'seq': self.seq, 'monotonic_ns': time.monotonic_ns(),
                 'wall_time': time.time(), 'sample_rate_hz': self.settings.sample_rate_hz,
                 'sensor_ok': error is None and self._last_good is not None, 'error': error,
                 'sensor_errors': self.sensor_errors, **(self._last_good or {})}
        state_file.write_state(self.output, state)
        now = self._clock()
        if error is None and now - self._last_history >= self.settings.history_interval_s:
            self._last_history = now
            self._append_history(state)
        return state

    def _append_history(self, state):
        try:
            if os.path.exists(self.history) and os.path.getsize(self.history) > self.settings.history_max_bytes:
                os.replace(self.history, self.history + '.1')
            os.makedirs(os.path.dirname(self.history), exist_ok=True)
            fresh = not os.path.exists(self.history)
            with open(self.history, 'a', newline='') as handle:
                writer = csv.writer(handle)
                if fresh:
                    writer.writerow(['time', 'voltage_v', 'current_a', 'percentage', 'charge_ah', 'status'])
                writer.writerow([time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(state['wall_time'])),
                                 f"{state['voltage']:.3f}", f"{state['current']:.3f}", f"{state['percentage']:.4f}",
                                 f"{state['charge_ah']:.4f}", state['power_supply_status']])
        except OSError as exc:
            LOG.warning('history log not written: %s', exc)   # a full or read-only disk must not stop the measurement

    def run(self, stop: threading.Event, max_cycles: Optional[int] = None) -> None:
        period = 1.0 / self.settings.sample_rate_hz
        next_time, cycles = self._clock(), 0
        while not stop.is_set() and (max_cycles is None or cycles < max_cycles):
            self.cycle()
            cycles += 1
            next_time += period
            delay = next_time - self._clock()
            if delay < -period:   # fell behind (a stalled bus, a suspended process): do not burst to catch up
                next_time = self._clock()
            elif delay > 0:
                stop.wait(delay)
        self.engine.save_state()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog='python3 -m ina260_battery_monitor.service',
        description='Measure the battery continuously and publish its state as a JSON file. Reports only: it never '
                    'shuts anything down.')
    parser.add_argument('--config', action='append', default=None, metavar='YAML',
                        help='params file (repeatable, later wins; default: $INA260_BATTERY_CONFIG, /etc/ina260-battery-monitor/*.yaml, '
                             'the package config)')
    parser.add_argument('--output', default=None, help='state file to write (default: $INA260_BATTERY_STATE or the runtime directory)')
    parser.add_argument('--sensor', choices=['ina260', 'mock'], default=None, help='sensor backend (default: from the config)')
    parser.add_argument('--once', action='store_true', help='run one cycle, print the state and exit')
    parser.add_argument('-v', '--verbose', action='store_true')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        stream=sys.stderr)

    config, settings = load_settings(args.config or default_config_paths())
    if args.sensor:
        settings.sensor = args.sensor
    if args.output:
        settings.state_output_path = args.output
    try:
        sensor = make_sensor(settings)
    except HardwareMissing as exc:
        LOG.warning('%s; nothing to measure, exiting', exc)
        return 0   # a permanent condition for this robot: a supervisor should not respawn it
    service = BatteryService(config, settings, sensor)
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    LOG.info('measuring: sensor=%s rate=%.0f Hz output=%s charge state=%s', settings.sensor, settings.sample_rate_hz,
             service.output, config.state_file_path)
    try:
        if args.once:
            print(json.dumps(service.cycle(), indent=2))
        else:
            service.run(stop)
    finally:
        service.engine.save_state()
        sensor.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
