# INA260 ROS 2 Battery Monitor

![Project Status](https://img.shields.io/badge/Status-Active-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Kilted%20%7C%20Lyrical-blue?style=flat&logo=ros&logoSize=auto)
![Python](https://img.shields.io/badge/Python-3-blue?style=flat&logo=python&logoColor=white)
[![CI](https://github.com/adityakamath/ina260_battery_monitor/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/ina260_battery_monitor/actions/workflows/ci.yml)
![License](https://img.shields.io/github/license/adityakamath/ina260_battery_monitor?label=License)

Measures an [Adafruit INA260](https://www.adafruit.com/product/4226) current/voltage/power sensor **continuously**,
in a small service that has no ROS in it, and publishes
[`sensor_msgs/BatteryState`](https://docs.ros.org/en/kilted/p/sensor_msgs/interfaces/msg/BatteryState.html) from it.
Charge and percentage come from software coulomb counting. The measuring runs whether or not the robot's launch does, so
the battery is tracked across launches and while charging with ROS off, and its level can be read with the stack down.

**Status:** Built and tested on a Raspberry Pi 5 running ROS 2 Kilted (Ubuntu 24.04, aarch64). CI also builds and tests it on Jazzy and Lyrical.
The service talks to the INA260 directly over Linux `i2c-dev` via `smbus2`.

## How it works

```mermaid
flowchart LR
    S["INA260<br/>I2C 0x40"] -->|"20 Hz"| SVC
    subgraph SVC["ina260-battery-monitor (systemd, no ROS)"]
        direction TB
        M["coulomb counter<br/>+ OCV recalibration"] --> E["ETA"]
    end
    SVC -->|"atomic write"| F[("state.json<br/>/run/ina260-battery-monitor")]
    SVC --> H[("history.csv<br/>persisted charge")]
    F --> N["battery_monitor_node"]
    F --> C["ina260_battery_status<br/>(no ROS)"]
    N --> BS(["/battery_state"])
    N --> D(["/diagnostics"])
    BS --> EV["battery_events_node"]
    EV --> L[["SetBool services<br/>/battery_low, /battery_critical<br/>/battery_full, /charger_connected"]]
```

- **The service owns the measuring.** It samples the INA260, runs the battery model and writes its state to one small
  JSON file. It only **reports**: it never shuts the machine down or acts on a low battery.
- **The ROS node only publishes.** It reads that file and turns each new sample into a `BatteryState` (and a diagnostics
  entry). It has no I2C, no model and no calibration of its own.
- **A silent service is visible.** If the state is older than `stale_after_s`, or the last sensor read failed, the node
  publishes **nothing** (the topic goes silent, so consumers notice) and puts an `ERROR` on `/diagnostics`; it never repeats
  an old reading. Publishing resumes by itself when the service is back.
- **Nothing is lost when ROS restarts.** Kill and relaunch the whole stack, or run with no stack at all: the charge keeps
  being integrated, and `ina260_battery_status` still answers.

Behaviour when the service goes away and comes back:

```mermaid
sequenceDiagram
    participant S as Service
    participant F as state.json
    participant N as battery_monitor_node
    participant R as ROS consumers
    S->>F: new sample (seq n)
    N->>F: read
    N->>R: /battery_state, diagnostics OK
    Note over S: service stops or sensor read fails
    N->>F: read (age > stale_after_s)
    N--xR: nothing published (topic silent)
    N->>R: /diagnostics ERROR
    Note over S: service restarts
    S->>F: new sample
    N->>F: read (fresh, new seq)
    N->>R: /battery_state resumes, diagnostics OK
```

Each tick of the node:

```mermaid
flowchart TD
    A["timer tick"] --> B["read state file"]
    B --> C{"readable and<br/>sensor_ok?"}
    C -- no --> X["publish nothing<br/>diagnostics ERROR"]
    C -- yes --> D{"age <= stale_after_s?"}
    D -- no --> X
    D -- yes --> E{"new seq?"}
    E -- yes --> P["publish /battery_state"]
    E -- no --> Q["skip (already published)"]
    P --> G["diagnostics (1 Hz)"]
    Q --> G
```

### Code layout

| Module | What it holds |
|---|---|
| `service.py` | The systemd service: samples the sensor, writes the state file and the history log (no ROS) |
| `engine.py` | The battery model (no ROS): OCV tables, the coulomb counter with its rest recalibration and persistence, the ETA smoother, and the engine that combines them |
| `ina260_sensor.py` | Register-level INA260 access over I2C |
| `state_file.py` | Writing, reading and ageing the state file, shared by the service, the node and the status command |
| `status.py` | `ina260_battery_status`: prints the state file, no ROS |
| `battery_monitor_node.py` | Publishes `BatteryState` and diagnostics from the state file |
| `battery_events_node.py` | The `/battery_low`, `/battery_critical`, `/battery_full` and `/charger_connected` services, the charger-presence detector they use, and `main_combined`, which runs both nodes in one process (the `battery_nodes` executable) |
| `calibrate.py` | `ina260_calibrate`: the one-time setup wizard (see [Calibration](#calibration)) |

## Features

- **Continuous measurement** in a systemd service (`Restart=always`), independent of ROS and of any launch
- **Direct register access**: reads bus voltage and current straight off the INA260's registers (`smbus2`), decoded per the
  TI INA260 datasheet (SBOS866), and computes power as voltage x current - no Blinka platform-detection layer in the loop
- **Software coulomb counting**: integrates current over time for a continuous charge/percentage estimate
  (`engine.py`)
- **Rest-triggered OCV recalibration**: bounds coulomb-counting drift by snapping the accumulator back to an
  open-circuit-voltage-derived estimate whenever the pack has been idle past `rest_settle_s` - see
  [Design notes](#design-notes)
- **State persistence**: accumulated charge is periodically written to disk and reloaded on startup, so a restart doesn't
  lose track of SoC mid-discharge; state older than `state_max_stale_s` is distrusted and the estimate reseeds from OCV
- **History log**: one line every `history_interval_s` (voltage, current, percentage) in `history.csv`, rotated at 5 MB
- **Configurable pack model**: cell count, chemistry (`LIPO`/`LION`), design capacity, and voltage cutoffs for
  `power_supply_health`/`power_supply_status` are all parameters
- **Readable without ROS**: `ina260_battery_status` and the JSON state file work with the robot stack down
- **Service-backed battery events** (`battery_events_node`): turns `/battery_state` into discrete `std_srvs/SetBool` events -
  low/critical/full battery - for anything that watches `_service_event` introspection, like a spoken indicator (see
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

```mermaid
flowchart LR
    BAT["Battery +"] --> V["INA260<br/>VIN+ to VIN-"]
    V --> Y(("Y-split"))
    Y --> CH["charge port"]
    Y --> LD["robot load"]
    BN["Battery -"] --- GND["common ground<br/>(also INA260 logic GND)"]
    GND --- CH
    GND --- LD
```

## Quick Start

```bash
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/ina260_battery_monitor.git
cd ~/ros2_ws
colcon build --packages-select ina260_battery_monitor
source install/setup.bash
```

**1. Install the service** (once per robot; needs `sudo`, and your user must be in the `i2c` group):

```bash
~/ros2_ws/src/ina260_battery_monitor/scripts/install-service.sh                       # package config
scripts/install-service.sh --config config/battery.yaml --config my_overrides.yaml     # layered configs, later wins
scripts/install-service.sh --dry-run                                                   # show what it would write
```

It copies [`systemd/ina260-battery-monitor.service`](systemd/ina260-battery-monitor.service) into `/etc/systemd/system`,
writes `/etc/ina260-battery-monitor/environment` (where this package is installed, and the `--config` list), then enables and
starts the service, and puts an `ina260_battery_status` command in `/usr/local/bin` (it needs no ROS). `--user NAME` runs it as another user (the unit defaults to `ubuntu`).

**2. Check it:**

```bash
ina260_battery_status          # 18.1%  11.41 V  +0.87 A  charging  (state 0.0 s old)
systemctl status ina260-battery-monitor
journalctl -u ina260-battery-monitor -f
```

**3. Run the ROS side** (publishes `/battery_state`, `/diagnostics` and the events):

```bash
ros2 launch ina260_battery_monitor battery_monitor.launch.py
```

The launch arguments are `battery_params_file`, `battery_overrides_file`, `battery_single_process` and `frame_prefix` (default empty; the `BatteryState` header frame becomes `<frame_prefix>base_link`, e.g. `robot1/base_link`).

Topic and service names are relative, so under a robot namespace (e.g. `/robot1`) they move with the nodes: `/battery_state` becomes `/robot1/battery_state`, and the same for `/battery_low`, `/diagnostics` and the rest. With no namespace nothing changes.

The checked-in [`config/battery.yaml`](config/battery.yaml) defaults match Seeed
Studio's LeKiwi kit stock battery (E326S, 3S1P Li-ion, 2550 mAh). Running a different
pack? Edit the file (cell count, chemistry, capacity, voltage cutoffs, I2C address) or
run the [calibration wizard](#calibration) below before relying on the published values.

## Using it

### Read the battery without ROS

```bash
ina260_battery_status                 # one line; exit status 0 fresh, 2 missing or stale
ina260_battery_status --json          # the whole state, plus `fresh`, `age_s` and `path`
ina260_battery_status --max-age 5     # how old counts as stale (default 2 s)
cat /run/ina260-battery-monitor/state.json
```

[`ros2_launch_manager`](https://github.com/adityakamath/ros2_launch_manager) reads the same file for its battery guard (`source: file`, `path: /run/ina260-battery-monitor/state.json`, `field: percentage`), so a stack start can be refused or warned about on a low battery. It needs only the service, not the ROS node.

### The state file

One JSON object, replaced atomically (`rename`) on every sample, mode `0644`. Ages use `monotonic_ns`, which every process
on the machine shares, so an age does not jump when the wall clock is corrected.

| Field | Meaning |
|---|---|
| `version`, `seq` | Schema version (1), and a counter that goes up every sample |
| `monotonic_ns`, `wall_time` | When it was written (`CLOCK_MONOTONIC` ns; Unix seconds) |
| `sensor_ok`, `error`, `sensor_errors` | Whether the last I2C read worked, why not, and how many have failed. The last good values stay in the file, flagged |
| `voltage`, `current`, `power` | Volts, amps (positive = charging), watts |
| `charge_ah`, `percentage` | Estimated charge (Ah) and state of charge (0 to 1) |
| `capacity_ah`, `design_capacity_ah` | Both equal the design capacity (no fade tracking yet) |
| `power_supply_status`, `_health`, `_technology` | The `sensor_msgs/BatteryState` codes |
| `time_to_full_s`, `time_to_empty_s`, `smoothed_current_a` | ETA from the smoothed current; `null` when idle |
| `serial_number`, `location`, `present`, `cell_count`, `chemistry` | Pack identity |

Any program can read it: open, parse, check that `sensor_ok` is true and that `monotonic_ns` is recent.

### The ROS node

- `/battery_state` (`sensor_msgs/BatteryState`): each new service sample once, at most `publish_rate_hz` times a second.
- `/diagnostics`: `battery: ina260` at `diagnostics_rate_hz` - the time-to-full/time-to-empty figure (see
  [below](#time-to-full--time-to-empty)), `ERROR` when the service is not running, has stopped updating or its sensor read
  failed, and `ERROR` for a dead pack.
- When the service is down the topic is **silent**, by design. Seeing no `/battery_state` while the node runs means the
  service is not running: `systemctl status ina260-battery-monitor`.

### Without hardware (tests, sim)

```bash
python3 -m ina260_battery_monitor.service --sensor mock --once                   # one cycle, prints the state
python3 -m ina260_battery_monitor.service --sensor mock --output /tmp/state.json  # keep running with a fixed 11.1 V, -1 A
INA260_BATTERY_STATE=/tmp/state.json ros2 run ina260_battery_monitor battery_monitor_node
```

`mock_voltage` and `mock_current` in `battery_service` set what the mock reads. `INA260_BATTERY_STATE` points the service,
the node and `ina260_battery_status` at another state file.

### Files and paths

| What | Where |
|---|---|
| State file (read by everything) | `$INA260_BATTERY_STATE`, else `/run/ina260-battery-monitor/state.json`, else `$XDG_RUNTIME_DIR/ina260-battery-monitor/`, else `/tmp/ina260-battery-monitor/` |
| Persisted charge (`state_file_path`) | `/var/lib/ina260-battery-monitor/state.yaml` when that directory exists, else `~/.local/state/ina260-battery-monitor/state.yaml` |
| History log | `history.csv` next to the persisted charge (`history_log_path` to move it) |
| Service config | `--config` (repeatable, later wins), else `$INA260_BATTERY_CONFIG`, else `/etc/ina260-battery-monitor/*.yaml`, else the package's `config/battery.yaml` |

### Managing the service

```bash
sudo systemctl restart ina260-battery-monitor      # after editing a config file
sudo systemctl stop ina260-battery-monitor         # the node then goes silent and reports an ERROR - expected
sudo systemctl disable --now ina260-battery-monitor
```

The unit runs the service as an ordinary user with the system `python3` and this package on `PYTHONPATH`, so after moving the
workspace re-run `install-service.sh`. Only the service reads the sensor in normal operation, but I2C reads are atomic
transactions: [`ina260_calibrate`](#calibration) can run while the service is up.

## Calibration

`ina260_calibrate` is a standalone CLI (no ROS graph needed, and it can run while the battery service is up) for working out
`config/battery.yaml`'s pack-specific values (the `battery_service` section) after wiring the battery to the INA260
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

All parameters live in [`config/battery.yaml`](config/battery.yaml), in two sections. **`battery_service`** is read by the
service (with `--config`); **`battery_monitor_node`** is read by the ROS node (a normal ROS params file). An older file that
still has the pack-model keys under `battery_monitor_node` keeps working: the service reads them, and `battery_service` wins.

### `battery_service` (the measuring service)

| Parameter | Default | Description |
|---|---|---|
| `sensor` | `ina260` | `ina260` (I2C) or `mock` (no hardware: tests, sim) |
| `i2c_bus` | `1` | Linux I2C bus number (`/dev/i2c-N`) |
| `i2c_address` | `0x40` | INA260 I2C address (`0x40`-`0x4F` via `ADDR` pins) |
| `sample_rate_hz` | `20.0` | How often the sensor is read - fast on purpose, see `/charger_connected` below |
| `state_output_path` | `""` | The state file; empty: see [Files and paths](#files-and-paths) |
| `state_file_path` | `""` | Where the charge is persisted; empty: see [Files and paths](#files-and-paths) |
| `history_log_path` | `""` | The history log; empty: next to the persisted charge |
| `history_interval_s` | `10.0` | Seconds between history lines |
| `current_polarity_inverted` | `false` | Flip current sign if wiring reads charging as negative |
| `chemistry` | `LION` | `LIPO` or `LION` - selects the OCV table in `engine.py` |
| `cell_count` | `3` | Series cell count |
| `design_capacity_ah` | `2.55` | Pack design capacity |
| `voltage_min_per_cell` | `3.0` | Below this → `power_supply_health = DEAD` |
| `voltage_max_per_cell` | `4.2` | Above this → `power_supply_health = OVERVOLTAGE` |
| `min_operating_voltage_v` | `10.5` | Pack voltage below which the robot should not be driven while discharging (3S: 3.5 V per cell, just above the 10.4 V at which this pack cut out under 1.7 A; the pack sags about 0.2 V per amp, so 10.8 V already blocked at about half charge with the stack idle). Read by other tools, such as the ros2-skill motion gate; the service itself does not act on it |
| `idle_current_threshold_a` | `0.05` | `\|current\|` below this → `NOT_CHARGING`/`FULL` status |
| `rest_current_threshold_a` | `0.05` | `\|current\|` below this counts as "at rest" for OCV recalibration |
| `rest_settle_s` | `60.0` | Must be at rest this long before recalibrating from OCV |
| `state_save_interval_s` | `90.0` | How often the charge is written to disk |
| `state_max_stale_s` | `3600.0` | Discard a saved charge older than this; reseed from OCV instead |
| `eta_current_ema_alpha` | `0.01` | EMA smoothing factor for the current used in the ETA (~5 s time constant at 20 Hz) - lower is smoother/slower to react |
| `serial_number`, `location` | `""` | `BatteryState.serial_number` / `.location` |

### `battery_monitor_node` (the ROS publisher)

| Parameter | Default | Description |
|---|---|---|
| `publish_rate_hz` | `20.0` | Most `BatteryState` messages per second; each new service sample goes out once |
| `frame_id` | `base_link` | Header frame ID on published messages |
| `state_source_path` | `""` | The state file to read; empty: the service's default |
| `stale_after_s` | `2.0` | A state older than this (or a failed sensor read) is stale: publish nothing, `ERROR` on `/diagnostics` |
| `publish_diagnostics` | `true` | Publish time-to-full/time-to-empty as a `DiagnosticArray` entry (see below) |
| `diagnostics_topic` | `diagnostics` | Topic for the battery `DiagnosticArray` entry |
| `diagnostics_rate_hz` | `1.0` | How often the diagnostics entry is published |

## Time-to-full / time-to-empty

`sensor_msgs/BatteryState` has no field for this, so it's published as a `diagnostic_msgs/DiagnosticArray`
entry (`status.name = 'battery: ina260'`) instead of a custom message - the same convention
`lekiwi_navigation`'s `waypoint_recorder_node` already uses for its own derived, non-`BatteryState` data.

Current is EMA-smoothed in the service (`eta_current_ema_alpha`) before the estimate, since a single raw reading is noisy
enough (motor draw spikes, I2C jitter) that dividing by it directly would make the ETA jitter wildly between
publishes. See `engine.py`.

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
updates from a settled, at-rest reading (`ChargerPresenceDetector`, in `battery_events_node.py`),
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

```mermaid
flowchart TD
    A["new sample (V, I)"] --> B{"first reading?"}
    B -- yes --> C{"saved charge fresh<br/>(within state_max_stale_s)?"}
    C -- yes --> D["seed from saved charge"]
    C -- no --> E["seed from OCV(V)"]
    B -- no --> F["integrate I over dt"]
    D --> J
    E --> J
    F --> G{"|I| <= rest threshold<br/>for rest_settle_s?"}
    G -- yes --> H["snap charge to OCV(V)"]
    G -- no --> I["keep integrated charge"]
    H --> J["percentage, status, ETA"]
    I --> J
    J --> K["save charge periodically"]
```

The first reading only seeds the counter; integration starts with the next sample.

**Why a service, not a node.** The measuring used to live in the ROS node, so it stopped whenever the launch did: current was
not integrated while the stack was down, a long gap made the saved charge stale (`state_max_stale_s`) and the estimate fell
back to a resting-voltage guess, and the battery could not be read at all with the stack off. A separate process that
samples around the clock fixes all three, keeps the model in one place, and leaves the ROS side a thin publisher. The service
has no ROS dependency, so it also stays independent of the middleware.

**Why a file, not a socket.** A small JSON file replaced by `rename` is the simplest interface that works for every reader:
atomic, readable with `cat`, no connection to manage, and a reader that starts late or restarts needs nothing from the writer.
It lives on tmpfs (`/run`), so the 20 Hz writes cost no flash wear.

## Limitations

**Rest detection can be fooled by a balanced charge + load.** With the [wiring](#wiring)
above, "net current near zero" is how `engine.py` decides the pack is at rest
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
