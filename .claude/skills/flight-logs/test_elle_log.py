"""Tests for elle_log.py on made-up logs (needs numpy, not pyulog):

  python3 -B .claude/skills/flight-logs/test_elle_log.py
"""

import contextlib
import io
import sys
import types
import unittest

import numpy as np

sys.modules.setdefault("pyulog", types.SimpleNamespace(ULog=None))
import elle_log  # noqa: E402


def make_log(seconds, **changes):
    """A disarmed session at rest; `changes` replaces fields: message={field: value}."""
    def msg(hz, **fields):
        t = np.arange(0, seconds, 1 / hz)
        return {"timestamp": (1e6 + 1e6 * t).astype(np.uint64), **{k: np.full(len(t), v) for k, v in fields.items()}}

    engine = {f"{side}_{field}": 0 for side in ("left", "right")
              for field in ("target_erpm", "voltage_mv", "erpm", "throttle")}
    m = {
        "controller": msg(200),
        "commands": msg(100, attitude_mode=1),
        "system_status": msg(8, armed=0, loop_time_us=300),
        "engine_data": msg(100, **engine),
        "core1_load": msg(1, wakes=1000, busy_avg_us=100, busy_max_us=400, mag_max_us=900, baro_max_us=900, max_drain=1),
    }
    for name, fields in changes.items():
        for k, v in fields.items():
            m[name][k][:] = v
    log = elle_log.Log.__new__(elle_log.Log)
    log.path = elle_log.Path(f"{seconds}s.ulg")
    log.ulog = types.SimpleNamespace(dropouts=[])
    log.m = m
    log.t0 = 1_000_000
    return log


def output(cmd, *logs):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        cmd(list(logs), None)
    return out.getvalue()


class ElleLog(unittest.TestCase):
    def test_esc_sees_a_disarmed_target_on_either_engine(self):
        self.assertIn("disarmed: left 0, right 0 samples", output(elle_log.cmd_esc, make_log(2)))
        for side, want in (("left", "left 200, right 0"), ("right", "left 0, right 200")):
            log = make_log(2, engine_data={f"{side}_target_erpm": 20_000})
            self.assertIn(f"disarmed: {want} samples", output(elle_log.cmd_esc, log))

    def test_timing_survives_a_log_of_one_core1_window(self):
        out = output(elle_log.cmd_timing, make_log(0.9), make_log(20))
        self.assertIn("one core1_load window only", out)
        self.assertIn("== 20s.ulg", out)
        self.assertIn("busy max p50 / p99 / max 400 / 400 / 400", out)


if __name__ == "__main__":
    unittest.main()
