"""Publishes sensor_msgs/BatteryState from the battery service's state file.

The measuring is done by ``ina260_battery_monitor.service`` (a systemd service, no ROS): it owns the INA260, integrates
charge continuously and writes its state to a small JSON file. This node only reads that file and turns it into ROS
messages, so the battery keeps being tracked across launches and the node has no I2C, no model and no calibration of its
own. See service.py for the measuring side and README.md for the parameters.

When the service is not running, or its last sensor read failed, the state is stale: the node publishes nothing (the
topic goes silent, so consumers see it) and reports an ERROR on /diagnostics instead of repeating an old reading.
"""

import signal
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from ina260_battery_monitor import state_file
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState

_HEALTH_GOOD = BatteryState.POWER_SUPPLY_HEALTH_GOOD


def _format_duration(seconds: float) -> str:
    minutes = seconds / 60.0
    if minutes < 60.0:
        return f'{minutes:.0f} min'
    return f'{minutes / 60.0:.1f} h'


def state_to_battery_state(state: dict, frame_id: str, stamp) -> BatteryState:
    """The BatteryState for one published service state."""
    msg = BatteryState()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.voltage = float(state['voltage'])
    msg.temperature = float('nan')
    msg.current = float(state['current'])
    msg.charge = float(state['charge_ah'])
    msg.capacity = float(state['capacity_ah'])
    msg.design_capacity = float(state['design_capacity_ah'])
    msg.percentage = float(state['percentage'])
    msg.power_supply_status = int(state['power_supply_status'])
    msg.power_supply_health = int(state['power_supply_health'])
    msg.power_supply_technology = int(state['power_supply_technology'])
    msg.present = bool(state.get('present', True))
    msg.cell_voltage = []
    msg.cell_temperature = []
    msg.location = state.get('location', '')
    msg.serial_number = state.get('serial_number', '')
    return msg


def state_to_diagnostics(state, fresh: bool) -> DiagnosticStatus:
    """The ``battery: ina260`` diagnostic: ETA when it is known, ERROR when the service is silent or the pack is dead."""
    status = DiagnosticStatus()
    status.name = 'battery: ina260'
    if state is None:
        status.level, status.message = DiagnosticStatus.ERROR, 'battery service not running (no state file)'
        return status
    status.hardware_id = state.get('serial_number', '')
    age = state_file.age_s(state)
    if not fresh:
        status.level = DiagnosticStatus.ERROR
        status.message = (f"battery sensor read failed: {state.get('error')}" if not state.get('sensor_ok')
                          else f'battery service stopped updating ({age:.0f} s ago)')
        return status
    status.level = DiagnosticStatus.OK if state['power_supply_health'] == _HEALTH_GOOD else DiagnosticStatus.ERROR
    values = [KeyValue(key='smoothed_current_a', value=f"{state['smoothed_current_a']:.3f}")]
    if state.get('time_to_full_s') is not None:
        values.append(KeyValue(key='time_to_full_sec', value=f"{state['time_to_full_s']:.0f}"))
        status.message = f"Charging - {_format_duration(state['time_to_full_s'])} to full"
    elif state.get('time_to_empty_s') is not None:
        values.append(KeyValue(key='time_to_empty_sec', value=f"{state['time_to_empty_s']:.0f}"))
        status.message = f"Discharging - {_format_duration(state['time_to_empty_s'])} to empty"
    else:
        status.message = 'Idle - no ETA (current within idle threshold)'
    status.values = values
    return status


class BatteryMonitorNode(Node):

    def __init__(self, **kwargs):
        super().__init__('battery_monitor_node', **kwargs)

        # The rate this node publishes at; the service samples at its own rate (20 Hz by default) and the node publishes
        # each new sample at most this often. the charger-presence windows in battery_events_node.py are in samples, so keep them in step.
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('state_source_path', '')   # empty: the service's default path (INA260_BATTERY_STATE or /run/...)
        self.declare_parameter('stale_after_s', 2.0)      # a state older than this is stale: publish nothing, report ERROR
        self.declare_parameter('publish_diagnostics', True)
        self.declare_parameter('diagnostics_topic', 'diagnostics')
        self.declare_parameter('diagnostics_rate_hz', 1.0)

        self._frame_id = self.get_parameter('frame_id').value
        self._path = self.get_parameter('state_source_path').value or state_file.default_path()
        self._stale_after_s = self.get_parameter('stale_after_s').value
        self._publish_diagnostics_enabled = self.get_parameter('publish_diagnostics').value

        self._publisher = self.create_publisher(BatteryState, 'battery_state', 10)
        if self._publish_diagnostics_enabled:
            self._diagnostics_pub = self.create_publisher(DiagnosticArray, self.get_parameter('diagnostics_topic').value, 10)
        self._diagnostics_period_s = 1.0 / self.get_parameter('diagnostics_rate_hz').value
        self._last_diagnostics = 0.0
        self._last_seq = None
        self._was_fresh = None

        self._timer = self.create_timer(1.0 / self.get_parameter('publish_rate_hz').value, self._on_timer)
        self.get_logger().info(f'battery_state from the battery service state file {self._path}')

    def _on_timer(self):
        state = state_file.read_state(self._path)
        fresh = state_file.is_fresh(state, self._stale_after_s)
        if fresh != self._was_fresh:   # log the change, not every tick
            self._was_fresh = fresh
            if fresh:
                self.get_logger().info('battery service is up: publishing battery_state')
            else:
                self.get_logger().warning(f'battery state is stale or missing ({self._path}): not publishing. Is the '
                                          f'ina260-battery-monitor service running?')
        if fresh and state['seq'] != self._last_seq:
            self._last_seq = state['seq']
            self._publisher.publish(state_to_battery_state(state, self._frame_id, self.get_clock().now().to_msg()))
        if self._publish_diagnostics_enabled:
            now = time.monotonic()
            if now - self._last_diagnostics >= self._diagnostics_period_s:
                self._last_diagnostics = now
                msg = DiagnosticArray()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.status = [state_to_diagnostics(state, fresh)]
                self._diagnostics_pub.publish(msg)


def main(args=None):
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BatteryMonitorNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
