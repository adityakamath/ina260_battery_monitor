# INA260 ROS 2 Battery Monitor

![Project Status](https://img.shields.io/badge/Status-Active-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Kilted%20%7C%20Jazzy-blue?style=flat&logo=ros&logoSize=auto)
![Python](https://img.shields.io/badge/Python-3-blue?style=flat&logo=python&logoColor=white)
[![CI](https://github.com/adityakamath/ina260_battery_monitor/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/ina260_battery_monitor/actions/workflows/ci.yml)
![License](https://img.shields.io/github/license/adityakamath/ina260_battery_monitor?label=License)

Publishes [`sensor_msgs/BatteryState`](https://docs.ros.org/en/kilted/p/sensor_msgs/interfaces/msg/BatteryState.html)
from an [Adafruit INA260](https://www.adafruit.com/product/4226) current/voltage/power
sensor over I2C, with software coulomb counting for charge and percentage estimation.

**Status:** Built and tested on a Raspberry Pi 5 running ROS 2 Kilted (Ubuntu 24.04, aarch64). CI also builds and tests it on Jazzy and Lyrical.
Talks to the INA260 directly over Linux `i2c-dev` via `smbus2`.

## Features

- **Direct register access**: reads bus voltage and current straight off the
  INA260's registers (`smbus2`), decoded per the TI INA260 datasheet (SBOS866), and
  computes power as voltage x current - no Blinka platform-detection layer in the loop
- **Software coulomb counting**: integrates current over time for a continuous
  charge/percentage estimate (`coulomb_counter.py`)
- **Rest-triggered OCV recalibration**: bounds coulomb-counting drift by snapping the
  accumulator back to an open-circuit-voltage-derived estimate whenever the pack has
  been idle past `rest_settle_s` - see [Design notes](#design-notes)
- **State persistence**: accumulated charge is periodically written to disk and
  reloaded on startup, so a restart doesn't lose track of SoC mid-discharge; state
  older than `state_max_stale_s` is distrusted and the estimate reseeds from OCV instead
- **Configurable pack model**: cell count, chemistry (`LIPO`/`LION`), design capacity,
  and voltage cutoffs for `power_supply_health`/`power_supply_status` are all parameters
- **Service-backed battery events** (`battery_events_node`): turns `/battery_state` into
  discrete `std_srvs/SetBool` events - low/critical/full battery - for anything that
  watches `_service_event` introspection, like a spoken indicator (see
  [Battery events](#battery-events))

## Wiring

Insert the INA260 in series with only the battery's `+` line, upstream of any Y-split
to a charge port and the robot's load - i.e. `VIN+`/`VIN-` between the battery and the
split, `-`/ground running straight through as a continuous common bus. That placement
makes the sensor see **net battery current** (charge current in minus load current out)
as a single signed value, which is exactly what the coulomb counter needs and handles
correctly even while the pack is being charged and driving the robot at the same time -
see [Limitations](#limitations) for the one case this placement can't distinguish.
The INA260's logic-side `GND` (its I2C/STEMMA connector, separate from the `VIN+`/`VIN-`
sense path) needs to share a ground reference with whatever it talks I2C to - normal on a
single-battery robot where that host is powered from the same pack, but worth a
continuity check (battery `-` to INA260 `GND`) if voltage readings look off.

## Quick Start

```bash
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/ina260_battery_monitor.git
cd ~/ros2_ws
colcon build --packages-select ina260_battery_monitor
source install/setup.bash
ros2 launch ina260_battery_monitor battery_monitor.launch.py
```

The launch arguments are `battery_params_file`, `battery_overrides_file`, `battery_single_process` and `frame_prefix` (default empty; the `BatteryState` header frame becomes `<frame_prefix>base_link`, e.g. `robot1/base_link`).

Topic and service names are relative, so under a robot namespace (e.g. `/robot1`) they move with the nodes: `/battery_state` becomes `/robot1/battery_state`, and the same for `/battery_low`, `/diagnostics` and the rest. With no namespace nothing changes.

The checked-in [`config/battery.yaml`](config/battery.yaml) defaults match Seeed
Studio's LeKiwi kit stock battery (E326S, 3S1P Li-ion, 2550 mAh). Running a different
pack? Edit the file (cell count, chemistry, capacity, voltage cutoffs, I2C address) or
run the [calibration wizard](#calibration) below before relying on the published values.

## Calibration

`ina260_calibrate` is a standalone CLI (no ROS graph needed) for working out
`config/battery.yaml`'s pack-specific values after wiring the battery to the INA260
and the INA260 to the RPi over I2C:

```bash
ros2 run ina260_battery_monitor ina260_calibrate            # guided wizard
ros2 run ina260_battery_monitor ina260_calibrate monitor    # just stream live voltage/current/power
```

The wizard walks through connectivity, cell-count suggestion (from resting voltage),
chemistry selection, voltage cutoffs, a current-polarity check, and an optional
full-discharge capacity measurement, then offers to write the results straight into
`config/battery.yaml`. Voltage alone can't disambiguate everything automatically
(e.g. 12.0V is plausible as both 3S and 4S, and LIPO/LION look identical on voltage) -
it prompts for confirmation against the pack's label at each ambiguous step rather than
guessing.

The resting-voltage step actively checks current during sampling and warns (offering a
retry) if it wasn't near-zero the whole time - important with the [wiring](#wiring) above,
since "at rest" means disconnecting both the charger and any load, not just the load. The
capacity measurement tracks net current, so a charger left connected during the test is
netted out correctly rather than ignored.

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `i2c_bus` | `1` | Linux I2C bus number (`/dev/i2c-N`) |
| `i2c_address` | `0x40` | INA260 I2C address (`0x40`-`0x4F` via `ADDR` pins) |
| `publish_rate_hz` | `20.0` | `BatteryState` publish rate - fast on purpose, see `/charger_connected` below |
| `frame_id` | `base_link` | Header frame ID on published messages |
| `current_polarity_inverted` | `false` | Flip current sign if wiring reads charging as negative |
| `chemistry` | `LION` | `LIPO` or `LION` - selects the OCV table in `ocv_tables.py` |
| `cell_count` | `3` | Series cell count |
| `design_capacity_ah` | `2.55` | Pack design capacity |
| `voltage_min_per_cell` | `3.0` | Below this → `power_supply_health = DEAD` |
| `voltage_max_per_cell` | `4.2` | Above this → `power_supply_health = OVERVOLTAGE` |
| `idle_current_threshold_a` | `0.05` | `\|current\|` below this → `NOT_CHARGING`/`FULL` status |
| `rest_current_threshold_a` | `0.05` | `\|current\|` below this counts as "at rest" for OCV recalibration |
| `rest_settle_s` | `60.0` | Must be at rest this long before recalibrating from OCV |
| `state_file_path` | `<package>/state/state.yaml` | Where coulomb-counter state is persisted (gitignored, package-relative by default) |
| `state_save_interval_s` | `90.0` | How often state is written to disk |
| `state_max_stale_s` | `3600.0` | Discard saved state older than this; reseed from OCV instead |
| `serial_number` | `""` | `BatteryState.serial_number` |
| `location` | `""` | `BatteryState.location` |
| `publish_diagnostics` | `true` | Publish time-to-full/time-to-empty as a `DiagnosticArray` entry (see below) |
| `diagnostics_topic` | `diagnostics` | Topic for the battery `DiagnosticArray` entry |
| `diagnostics_rate_hz` | `1.0` | How often the diagnostics entry is published; the ETA smoothing itself still updates on every sample |
| `eta_current_ema_alpha` | `0.01` | EMA smoothing factor for the current used in the ETA calculation (~5s time constant at `publish_rate_hz=20`) - lower is smoother/slower to react |

## Time-to-full / time-to-empty

`sensor_msgs/BatteryState` has no field for this, so it's published as a `diagnostic_msgs/DiagnosticArray`
entry (`status.name = 'battery: ina260'`) instead of a custom message - the same convention
`lekiwi_navigation`'s `waypoint_recorder_node` already uses for its own derived, non-`BatteryState` data.

Current is EMA-smoothed (`eta_current_ema_alpha`) before the estimate, since a single raw reading is noisy
enough (motor draw spikes, I2C jitter) that dividing by it directly would make the ETA jitter wildly between
publishes. See `battery_eta.py`.

| `status.values` key | Present when | Meaning |
|---|---|---|
| `smoothed_current_a` | Always | The EMA-smoothed current used for the estimate below |
| `time_to_full_sec` | Smoothed current > `idle_current_threshold_a` (charging) | `(design_capacity_ah - charge_ah) / smoothed_current_a * 3600` |
| `time_to_empty_sec` | Smoothed current < `-idle_current_threshold_a` (discharging) | `charge_ah / \|smoothed_current_a\| * 3600` |

Neither key is present while `\|smoothed current\|` is within `idle_current_threshold_a` - there's no
meaningful rate to extrapolate from, and `status.message` says so (`"Idle - no ETA..."`) rather than
publishing a stale or divide-by-near-zero figure.

## Battery events

`battery_events_node` subscribes to `/battery_state` and turns it into discrete
`std_srvs/SetBool` events - the same service-plus-introspection pattern this workspace's
audio indicator already narrates for `/emergency_stop`, `/twist_switch`, etc. (see
`twist_switch_node.py` in `lekiwi_control` for the pattern this follows). It hosts each
service and calls it as its own client whenever a genuine edge fires - the only way to
produce the request/response traffic a passive `_service_event` observer needs to see,
since nothing external "calls" a battery threshold the way a person calls `/emergency_stop`.

It's launched together with `battery_monitor_node` from `battery_monitor.launch.py` (it
depends on `battery_monitor_node`'s `/battery_state`, so there's no meaningful way to run
one without the other) - both nodes read their own top-level key out of the same
`params_file`. By default both run in one process (the `battery_nodes` executable); `battery_single_process:=false` starts one process each, and `battery_events_node` is then respawned if it crashes:

```bash
ros2 launch ina260_battery_monitor battery_monitor.launch.py
```

| Service | Fires `true` when | Fires `false` when |
|---|---|---|
| `/battery_low` | `percentage` falls to/below `low_battery_threshold` | `percentage` climbs back above `low_battery_threshold + low_battery_hysteresis` |
| `/battery_critical` | `percentage` falls to/below `critical_battery_threshold` | `percentage` climbs back above `critical_battery_threshold + critical_battery_hysteresis` |
| `/battery_full` | `percentage` climbs to/above `full_battery_threshold` | `percentage` falls back below `full_battery_threshold - full_battery_hysteresis` |

Each is hysteresis-debounced so a value oscillating near a threshold doesn't spam repeat
calls; `/battery_low` and `/battery_critical` can both fire on the same reading if a drop
jumps straight past both.

### `/charger_connected` - no GPIO, current only

Not announced by `lekiwi_audio`: this detection is not reliable enough to speak.

With the INA260 wired between the battery and a Y-split (charge port + robot load - see
[Wiring](#wiring)), net current alone can't tell "charger connected but outpaced by the
robot's load" apart from "no charger at all" *under arbitrary motion* - both can produce the
same negative net reading. `/charger_connected` doesn't try to solve that case: it only ever
updates from a settled, at-rest reading (`ChargerPresenceDetector`, in `charger_presence.py`),
holding its last determination while the robot is active rather than guessing off a driving
reading.

"At rest" is inferred from the current signal's own stability (no motion data available at
this layer): once `charger_rest_window_samples` consecutive readings all fall within
`charger_rest_spread_threshold_a` of each other, that average is compared against
`no_charger_idle_current_a + charger_current_margin_a`.

Bench-measured on a real LeKiwi (2026-09-13): **-0.60 A** resting with the charger connected
vs. **-1.72 A** without - a clean 1.12 A gap, and (separately) **+0.88 A** vs. **-1.51 A**
while actually driving that session, though the driving case is not relied on - a heavier or
more sustained load than that could still exceed the charger's own output and read negative
even while connected, which is exactly the ambiguity a rest-only reading avoids. These
values are pack/robot-specific and must be recalibrated for a different pack or robot.

Once a determination exists, flipping it is debounced: the settled average has to clear the
threshold by `charger_hysteresis_a` and stay there for `charger_flip_confirm_samples` settled
readings in a row (any unsettled window resets the count), so a reading hovering near the
threshold can't toggle repeatedly. The first determination after startup
skips this and is made immediately.

Detection latency for the first determination is `charger_rest_window_samples / publish_rate_hz`
(~0.5 s at the `20.0` default). A later flip takes an additional `charger_flip_confirm_samples /
publish_rate_hz` (~2 s with the defaults) of settled readings on top of that.

| Parameter | Default |
|---|---|
| `battery_state_topic` | `battery_state` |
| `low_battery_threshold` / `low_battery_hysteresis` | `0.2` / `0.05` |
| `critical_battery_threshold` / `critical_battery_hysteresis` | `0.1` / `0.03` |
| `full_battery_threshold` / `full_battery_hysteresis` | `0.98` / `0.02` |
| `no_charger_idle_current_a` | `-1.72` |
| `charger_current_margin_a` | `0.4` |
| `charger_rest_spread_threshold_a` | `0.35` |
| `charger_rest_window_samples` | `10` |
| `charger_hysteresis_a` | `0.2` |
| `charger_flip_confirm_samples` | `40` |

## Design notes

Plain current-integration coulomb counting drifts without bound - ADC offset error and
timer jitter accumulate forever with nothing to correct them. This package bounds that
drift the same way cheap fuel-gauge ICs do it: keep integrating current for the
continuous estimate, but whenever the pack has been at rest (`\|current\| <=
rest_current_threshold_a`) for `rest_settle_s`, snap the accumulator back to what an
open-circuit-voltage lookup table says for the resting voltage.

`capacity` is currently always reported equal to `design_capacity` - there's no
capacity-fade tracking (no estimate of a "last full capacity" that degrades with pack
age/cycles).

`state_file_path` defaults to a `state/` directory inside the package itself (gitignored,
resolved relative to `battery_monitor_node.py`'s own file location) rather than `~/.ros` -
keeps persisted runtime state out of the home directory without hardcoding a path that
would break on a different machine or checkout location.

## Limitations

**Rest detection can be fooled by a balanced charge + load.** With the [wiring](#wiring)
above, "net current near zero" is how `coulomb_counter.py` decides the pack is at rest
and safe to recalibrate against the open-circuit-voltage table. But a charger and the
robot's load can also cancel to a near-zero *net* reading while both are actually
flowing - current is genuinely passing through the pack's internal resistance, so the
terminal voltage isn't the true open-circuit voltage that recalibration assumes. A single
net-current sensor at this location can't tell that state apart from genuine rest - there
just isn't a second measurement to disambiguate them with. In practice this only matters
if charge and load current happen to stay closely matched for the full `rest_settle_s`
window, which is a narrow condition rather than typical operation, but it's a real gap
worth knowing about rather than a solved case.

### Future work

- **Equivalent-circuit Kalman filter**: real fuel-gauge ICs (BQ series, MAX17048, etc.)
  fuse the coulomb-counting prediction with an OCV(SoC) + internal-resistance model in
  an EKF, giving an accurate SoC estimate continuously - even under load, not just at
  rest. This needs a real discharge-test characterization of the pack (OCV-SoC curve,
  internal resistance) that this package doesn't have yet; worth revisiting if
  coulomb-counting drift turns out to be a real problem in practice.
- **Capacity fade tracking**: distinguish `capacity` (last full capacity) from
  `design_capacity` as the pack ages.

## License

Apache-2.0
