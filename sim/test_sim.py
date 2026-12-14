"""Simulator tests (no server needed):  python3 -m unittest -v sim/test_sim.py"""
import argparse
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import virtual_factory as vf  # noqa: E402


def factory():
    args = argparse.Namespace(server="http://127.0.0.1:1", api_key="x" * 20, machines=4,
                              report=30, duration=0, seed=3, no_cli=True)
    return vf.Factory(args)


def run(f, m, start, seconds):
    for t in range(seconds):
        m.tick(start + t, 0)
    return m.state


class SimTests(unittest.TestCase):
    def test_threshold_port_matches_firmware_tests(self):
        t, _ = vf.compute_thresholds((0.1, 5), (4, 30), (7, 270))  # same as test_core.cpp
        self.assertAlmostEqual(t.off_amps, 1.66, places=2)
        self.assertAlmostEqual(t.work_mg, 90, places=1)
        self.assertAlmostEqual(t.work_exit_mg, 66, places=1)
        t, msg = vf.compute_thresholds((0.1, 5), (4, 60), (9, 65))
        self.assertEqual(t.work_mg, 0)
        self.assertIn("using current", msg)
        self.assertIsNone(vf.compute_thresholds((0.1, 5), (0.2, 30), (7, 270))[0])

    def test_states_from_synthetic_signals(self):
        f = factory()
        m = f.machines["lathe-01"]
        m.forced = ("work", 1e12)
        self.assertEqual(run(f, m, 1000, 10), "ACTIVE")
        self.assertAlmostEqual(m.amps, m.work_a, delta=0.6)
        m.forced = ("idle", 1e12)
        self.assertEqual(run(f, m, 1010, 30), "IDLE")
        m.forced = ("off", 1e12)
        self.assertEqual(run(f, m, 1040, 5), "OFF")

    def test_inrush_does_not_count_as_work(self):
        f = factory()
        m = f.machines["cnc-03"]
        m.th.work_amps, m.th.work_mg, m.th.work_exit_mg = 8, 10000, 10000  # current-only rule
        m.forced = ("off", 1e12)
        run(f, m, 0, 5)
        m.forced = ("idle", 1e12)
        m.tick(5, 0)
        self.assertGreater(m.amps, 20)        # surge
        self.assertEqual(m.state, "IDLE")     # but not "working"

    def test_detach_unplug_and_dropout(self):
        f = factory()
        m = f.machines["press-02"]
        m.forced = ("idle", 1e12)
        run(f, m, 0, 10)
        vf.handle(f, "detach press")
        self.assertEqual(run(f, m, 10, 10), "DETACHED")
        vf.handle(f, "attach press")
        self.assertEqual(run(f, m, 20, 15), "IDLE")
        vf.handle(f, "unplug press")
        m.forced = ("work", 1e12)
        m.stroke_s = 0
        self.assertEqual(run(f, m, 40, 30), "OFF")    # could be a neighbour at first
        self.assertEqual(run(f, m, 70, 40), "FAULT")  # a minute of vibration with no current
        vf.handle(f, "dropout press 60")
        self.assertGreater(m.dropout_until, 0)
        m.report(100)
        m.report(130)
        f.flush(110)
        self.assertEqual(len(m.outbox), 2)  # buffered while Wi-Fi is down

    def test_wear_and_spike(self):
        f = factory()
        m = f.machines["lathe-01"]
        vf.handle(f, "wear lathe 40")
        m.forced = ("work", 1e12)
        run(f, m, 0, 5)
        self.assertGreater(m.vib, m.work_mg * 1.2)
        d = f.machines["drill-04"]  # from a cold start: right after cutting, the
        vf.handle(f, "spike drill")  # hysteresis keeps a 2.5x idle level "working"
        d.forced = ("idle", 1e12)
        self.assertEqual(run(f, d, 5, 60), "IDLE")
        self.assertTrue(d.anomaly)

    def test_calibration_command(self):
        f = factory()
        m = f.machines["drill-04"]
        now = 0
        for cmd in ("cal_off", "cal_idle", "cal_active"):
            m.command(cmd, now)
            run(f, m, now, 25)
            now += 25
        self.assertTrue(m.cal_msg.startswith("saved"), m.cal_msg)
        self.assertGreater(m.th.off_amps, 0.3)

    def test_bad_cli_input(self):
        f = factory()
        for line in ("idle", "idle nosuch", "frobnicate lathe"):
            with self.assertRaises(ValueError):
                vf.handle(f, line)


if __name__ == "__main__":
    unittest.main()
