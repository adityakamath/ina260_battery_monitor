"""Turns continuous /battery_state readings into discrete SetBool service events.

lekiwi_audio's indicator_node only ever passively watches existing services' own
_service_event introspection (see its state_services parameter, and /emergency_stop,
/twist_switch, /waypoint_follow) - it never subscribes to sensor topics directly. This node
is what makes "battery low"/"battery full"/etc. a service-backed piece of state like
everything else it narrates: it hosts a SetBool per event, and calls that same service as
its own client whenever a genuine edge fires, purely to produce the request/response traffic
indicator_node already knows how to observe. The server side has no real side effect beyond
existing for introspection to see - callers here are trusted to only invoke set() on a
genuine edge, not every tick, since nothing de-duplicates repeated identical calls downstream.

Four events/services:
    /battery_low       - true once percentage falls to/below low_battery_threshold
    /battery_critical  - true once percentage falls to/below critical_battery_threshold
    /battery_full      - true once percentage rises to/above full_battery_threshold
    /charger_connected - true/false from a settled, at-rest current reading (see below)

The three percentage events are each an independent hysteresis watcher (see
_ThresholdWatcher) so a percentage oscillating near a threshold doesn't spam repeat calls;
each also has a "false" side for re-arming, but phrases.yaml only wires a phrase to "true"
for those three - this narrates the requested once-per-edge behavior while keeping the
underlying services genuinely two-sided for any other future consumer. `/charger_connected`
has no phrase: current-only detection is not reliable enough to announce.

A single net-current sensor can't tell "charger connected but outpaced by the robot's load"
apart from "no charger at all" under arbitrary motion - both can produce the same negative
net reading (see README "Wiring"). `/charger_connected` doesn't try to solve that under
load: it only ever updates from a settled, at-rest reading (ChargerPresenceDetector, in
the charger-presence section below), holding its last determination while the robot is active. Bench
measurements backing this are documented there.
"""

import signal
from collections import deque
from typing import Callable

import rclpy
from ina260_battery_monitor.battery_monitor_node import BatteryMonitorNode
from rclpy._rclpy_pybind11.service_introspection import ServiceIntrospectionState
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState
from std_srvs.srv import SetBool

# Matches the QoS /emergency_stop, /twist_switch and /waypoint_follow configure on their own
# introspection - required for indicator_node's late-join replay to actually receive anything.
STATE_SERVICE_QOS = QoSProfile(
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    liveliness=LivelinessPolicy.AUTOMATIC,
    liveliness_lease_duration=Duration(seconds=1),
)


# ----------------------------------------------------------------------------
# Charger presence from the battery current alone
#
# Charger-presence detection from /battery_state current alone - no GPIO.
#
# A single net-current sensor can't tell "charger connected but outpaced by load" apart from
# "no charger" under arbitrary motion - the two currents just add, and any net reading is
# consistent with many different (charger, load) pairs (see battery_events_node.py's module
# docstring). But when the robot is genuinely holding still, load collapses to the board's
# own quiescent draw, which is small and roughly constant for a given robot - so a resting
# current measurably above a calibrated no-charger baseline is a real, checkable signal.
# Bench-measured on a real LeKiwi (2026-09-13): -0.60 A resting with the charger connected
# vs. -1.72 A without, a clean 1.12 A gap.
#
# "Holding still" is inferred here from the current signal's own stability, not motion data
# (none is available at this layer): if current has stayed within a narrow spread for
# rest_window_samples consecutive readings, that's flat enough to trust as a rest reading. A
# wider spread means the robot is (or was, recently) doing something - the detector holds its
# last determination rather than guessing off a driving reading. This is a deliberate
# tradeoff, not an oversight: bench-testing while actually driving (2026-09-13) showed the
# charger signal can still separate cleanly under light load (-1.51 A vs +0.88 A that
# session), but there is no guarantee heavier/sustained load couldn't exceed the charger's
# own output and push net current negative even with it connected - only a rest reading is
# provably decidable from this one sensor, so only a rest reading is trusted here.
# ----------------------------------------------------------------------------

class ChargerPresenceDetector:

    def __init__(
        self,
        no_charger_idle_current_a: float,
        charger_current_margin_a: float,
        rest_spread_threshold_a: float,
        rest_window_samples: int,
        hysteresis_a: float = 0.2,
        flip_confirm_samples: int = 40,
    ):
        self._threshold_a = no_charger_idle_current_a + charger_current_margin_a
        self._hysteresis_a = hysteresis_a
        self._flip_confirm_samples = flip_confirm_samples
        self._flip_streak = 0
        self._rest_spread_threshold_a = rest_spread_threshold_a
        self._window = deque(maxlen=rest_window_samples)
        self._connected = None  # None = no determination made yet

    @property
    def connected(self):
        return self._connected

    def update(self, current_a: float):
        """Fold in one new current reading.

        Returns the new connected state (True/False) the instant it changes, else None -
        callers that only want to act on genuine edges (e.g. driving a SetBool service)
        can treat None as "nothing to do", matching this package's other watchers.
        """
        self._window.append(current_a)
        if len(self._window) < self._window.maxlen:
            return None

        if max(self._window) - min(self._window) > self._rest_spread_threshold_a:
            self._flip_streak = 0
            return None  # not settled - hold the last determination

        mean_current = sum(self._window) / len(self._window)
        if self._connected is None:
            self._connected = mean_current > self._threshold_a
            return self._connected

        # Flipping needs to clear the threshold by the hysteresis band and stay there for
        # flip_confirm_samples settled readings, so a reading hovering near the threshold
        # can't toggle repeatedly.
        if self._connected:
            wants_flip = mean_current < self._threshold_a - self._hysteresis_a
        else:
            wants_flip = mean_current > self._threshold_a + self._hysteresis_a
        self._flip_streak = self._flip_streak + 1 if wants_flip else 0
        if self._flip_streak < self._flip_confirm_samples:
            return None
        self._flip_streak = 0
        self._connected = not self._connected
        return self._connected



class _StateService:
    """Hosts a SetBool service and calls it as its own client to emit a state change.

    The server handler always succeeds - there's no real work to do beyond existing so
    that /<name>/_service_event carries the request. set() is fire-and-forget (no await,
    no blocking wait on the response): it's called from a synchronous topic callback, and
    since nothing here needs the result, waiting would only add reentrancy risk for no
    benefit - unlike bool_toggle_node's client, which awaits a *different* node's real
    response and therefore does need a reentrant callback group.
    """

    def __init__(self, node: Node, service_name: str):
        self._node = node
        self._service_name = service_name
        server = node.create_service(SetBool, service_name, self._handle_request)
        server.configure_introspection(
            node.get_clock(), STATE_SERVICE_QOS, ServiceIntrospectionState.CONTENTS
        )
        self._client = node.create_client(SetBool, service_name)

    def _handle_request(self, request, response):
        response.success = True
        response.message = ''
        return response

    def set(self, value: bool) -> None:
        if not self._client.service_is_ready():
            self._node.get_logger().warning(
                f'{self._service_name}: client not ready yet, skipping this update'
            )
            return
        self._client.call_async(SetBool.Request(data=value))


class _ThresholdWatcher:
    """Fires once per genuine hysteresis-debounced crossing of a percentage threshold.

    direction='falling': triggers when percentage drops to/below threshold; re-arms (and
    fires the reset side) once it climbs back above threshold + hysteresis.
    direction='rising': triggers when percentage climbs to/above threshold; re-arms once it
    drops back below threshold - hysteresis.
    """

    def __init__(
        self,
        threshold: float,
        hysteresis: float,
        direction: str,
        on_trigger: Callable[[], None],
        on_reset: Callable[[], None],
    ):
        assert direction in ('falling', 'rising')
        self._threshold = threshold
        self._hysteresis = hysteresis
        self._direction = direction
        self._on_trigger = on_trigger
        self._on_reset = on_reset
        self._armed = True

    def update(self, percentage: float) -> None:
        if self._direction == 'falling':
            triggers = self._armed and percentage <= self._threshold
            resets = not self._armed and percentage >= self._threshold + self._hysteresis
        else:
            triggers = self._armed and percentage >= self._threshold
            resets = not self._armed and percentage <= self._threshold - self._hysteresis

        if triggers:
            self._armed = False
            self._on_trigger()
        elif resets:
            self._armed = True
            self._on_reset()


class BatteryEventsNode(Node):

    def __init__(self, **kwargs):
        super().__init__('battery_events_node', **kwargs)

        self.declare_parameter('battery_state_topic', 'battery_state')
        self.declare_parameter('low_battery_threshold', 0.2)
        self.declare_parameter('low_battery_hysteresis', 0.05)
        self.declare_parameter('critical_battery_threshold', 0.1)
        self.declare_parameter('critical_battery_hysteresis', 0.03)
        self.declare_parameter('full_battery_threshold', 0.98)
        self.declare_parameter('full_battery_hysteresis', 0.02)

        # Bench-measured on a real LeKiwi (2026-09-13, see the charger-presence section below) - these three
        # are pack/robot-specific and must be recalibrated for a different pack or robot.
        self.declare_parameter('no_charger_idle_current_a', -1.72)
        self.declare_parameter('charger_current_margin_a', 0.4)
        self.declare_parameter('charger_rest_spread_threshold_a', 0.35)
        self.declare_parameter('charger_rest_window_samples', 10)
        self.declare_parameter('charger_hysteresis_a', 0.2)
        self.declare_parameter('charger_flip_confirm_samples', 40)

        low_threshold = self.get_parameter('low_battery_threshold').value
        critical_threshold = self.get_parameter('critical_battery_threshold').value
        full_threshold = self.get_parameter('full_battery_threshold').value
        if not critical_threshold < low_threshold < full_threshold:
            raise ValueError(
                f'thresholds must satisfy critical < low < full, got '
                f'critical={critical_threshold} low={low_threshold} full={full_threshold}'
            )

        self._battery_low = _StateService(self, 'battery_low')
        self._battery_critical = _StateService(self, 'battery_critical')
        self._battery_full = _StateService(self, 'battery_full')
        self._charger_connected = _StateService(self, 'charger_connected')
        self._charger_presence = ChargerPresenceDetector(
            no_charger_idle_current_a=self.get_parameter('no_charger_idle_current_a').value,
            charger_current_margin_a=self.get_parameter('charger_current_margin_a').value,
            rest_spread_threshold_a=self.get_parameter('charger_rest_spread_threshold_a').value,
            rest_window_samples=self.get_parameter('charger_rest_window_samples').value,
            hysteresis_a=self.get_parameter('charger_hysteresis_a').value,
            flip_confirm_samples=self.get_parameter('charger_flip_confirm_samples').value,
        )

        self._low_watcher = _ThresholdWatcher(
            low_threshold,
            self.get_parameter('low_battery_hysteresis').value,
            'falling',
            on_trigger=lambda: self._battery_low.set(True),
            on_reset=lambda: self._battery_low.set(False),
        )
        self._critical_watcher = _ThresholdWatcher(
            critical_threshold,
            self.get_parameter('critical_battery_hysteresis').value,
            'falling',
            on_trigger=lambda: self._battery_critical.set(True),
            on_reset=lambda: self._battery_critical.set(False),
        )
        self._full_watcher = _ThresholdWatcher(
            full_threshold,
            self.get_parameter('full_battery_hysteresis').value,
            'rising',
            on_trigger=lambda: self._battery_full.set(True),
            on_reset=lambda: self._battery_full.set(False),
        )

        battery_state_topic = self.get_parameter('battery_state_topic').value
        self.create_subscription(
            BatteryState, battery_state_topic, self._on_battery_state, 10
        )

        self.get_logger().info(
            f'battery_events_node ready: watching {battery_state_topic}, '
            f'low={low_threshold} critical={critical_threshold} full={full_threshold}'
        )

    def _on_battery_state(self, msg: BatteryState) -> None:
        percentage = msg.percentage
        if percentage == percentage:  # NaN = unmeasured, per the message's own contract
            self._low_watcher.update(percentage)
            self._critical_watcher.update(percentage)
            self._full_watcher.update(percentage)

        connected = self._charger_presence.update(msg.current)
        if connected is not None:
            self._charger_connected.set(connected)


def main(args=None):
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BatteryEventsNode()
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


def main_combined(args=None):
    """Run battery_monitor_node and battery_events_node in one process (the ``battery_nodes`` executable).

    The two always run together (events consumes the monitor's /battery_state) and each extra Python process costs a few
    percent of a core. Node names and parameters are unchanged, so the same params files apply.
    """
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    monitor = BatteryMonitorNode()
    events = BatteryEventsNode()
    executor = SingleThreadedExecutor()
    executor.add_node(monitor)
    executor.add_node(events)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        executor.shutdown()
        events.destroy_node()
        monitor.destroy_node()
        rclpy.try_shutdown()



if __name__ == '__main__':
    main()
