"""The battery service's published state: one small JSON file, replaced atomically.

The service writes it every sample; readers (the ROS node, ``ina260_battery_status``, anything else on the machine) just
open and parse it. A rename on the same filesystem is atomic, so a reader sees the old file or the new one, never a
torn one. Ages use ``monotonic_ns``: CLOCK_MONOTONIC is shared by every process on the machine, so an age does not
jump when the wall clock is corrected.
"""

import json
import os
import tempfile
import time
from typing import Optional

SCHEMA_VERSION = 1
ENV_PATH = 'INA260_BATTERY_STATE'
_NAME = 'ina260-battery-monitor'


def default_path() -> str:
    """Where the state lives: $INA260_BATTERY_STATE, else the service's runtime directory, else the user's.

    The systemd unit creates ``/run/ina260-battery-monitor`` (RuntimeDirectory), so that wins when it exists; a run by
    hand falls back to ``$XDG_RUNTIME_DIR`` and finally ``/tmp``. The service and every reader call this, so they agree.
    """
    if os.environ.get(ENV_PATH):
        return os.environ[ENV_PATH]
    for directory in (f'/run/{_NAME}', os.path.join(os.environ.get('XDG_RUNTIME_DIR', ''), _NAME)):
        if directory.startswith('/') and os.path.isdir(directory) and os.access(directory, os.W_OK | os.R_OK):
            return os.path.join(directory, 'state.json')
    if os.environ.get('XDG_RUNTIME_DIR'):
        return os.path.join(os.environ['XDG_RUNTIME_DIR'], _NAME, 'state.json')
    return os.path.join('/tmp', _NAME, 'state.json')


def write_state(path: str, state: dict) -> None:
    """Replace *path* with *state* atomically (creating the directory when needed)."""
    directory = os.path.dirname(path)
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, prefix='.state-', suffix='.json')
    try:
        with os.fdopen(fd, 'w') as handle:
            json.dump(state, handle, separators=(',', ':'), allow_nan=False)
        os.chmod(tmp, 0o644)   # mkstemp makes it 0600: the ROS node and the status command run as other users, too
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_state(path: str) -> Optional[dict]:
    """The published state, or None when the file is missing, unreadable or from another schema."""
    try:
        with open(path) as handle:
            state = json.load(handle)
    except (OSError, ValueError):
        return None
    if not isinstance(state, dict) or state.get('version') != SCHEMA_VERSION:
        return None
    return state


def age_s(state: dict, now_ns: Optional[int] = None) -> float:
    """Seconds since the service wrote *state* (infinite when it carries no timestamp)."""
    stamp = state.get('monotonic_ns')
    if not isinstance(stamp, int):
        return float('inf')
    return ((time.monotonic_ns() if now_ns is None else now_ns) - stamp) / 1e9


def is_fresh(state: Optional[dict], max_age_s: float, now_ns: Optional[int] = None) -> bool:
    """True when the service wrote *state* recently and its last sensor read worked."""
    return state is not None and bool(state.get('sensor_ok')) and age_s(state, now_ns) <= max_age_s
