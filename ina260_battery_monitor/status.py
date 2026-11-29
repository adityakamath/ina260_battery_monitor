"""Print the battery state the service publishes: ``ina260_battery_status [--json] [--max-age S]``.

Works with the robot stack down (it reads the service's file, not a ROS topic). Exit status: 0 fresh, 2 the file is
missing or stale (the service is not running, or its last sensor read failed).
"""

import argparse
import json
import sys

from ina260_battery_monitor import state_file

_STATUS = {0: 'unknown', 1: 'charging', 2: 'discharging', 3: 'not charging', 4: 'full'}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog='ina260_battery_status', description=__doc__.splitlines()[0])
    parser.add_argument('--path', default=None, help='state file (default: $INA260_BATTERY_STATE or the runtime directory)')
    parser.add_argument('--json', action='store_true', help='print the whole state as JSON')
    parser.add_argument('--max-age', type=float, default=2.0, help='seconds after which the state counts as stale (default 2)')
    args = parser.parse_args(argv)
    path = args.path or state_file.default_path()
    state = state_file.read_state(path)
    fresh = state_file.is_fresh(state, args.max_age)
    if args.json:
        print(json.dumps({**(state or {}), 'fresh': fresh, 'age_s': None if state is None else round(state_file.age_s(state), 2),
                          'path': path}, indent=2))
    elif state is None:
        print(f'no battery state at {path}: the service is not running')
    else:
        pct = state.get('percentage')
        text = 'sensor read failed' if not state.get('sensor_ok') else (
            f"{100 * pct:.1f}%  {state['voltage']:.2f} V  {state['current']:+.2f} A  "
            f"{_STATUS.get(state['power_supply_status'], '?')}")
        print(f"{text}  (state {state_file.age_s(state):.1f} s old{'' if fresh else ', STALE'})")
    return 0 if fresh else 2


if __name__ == '__main__':
    sys.exit(main())
