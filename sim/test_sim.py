"""Simulator tests (no server needed):  python3 -m unittest -v sim/test_sim.py

The engine under test is sim/engine.py, the Python port of firmware/monitor/monitor_core.h.
Everything here is [SIMULATED]."""
import argparse
import importlib.util
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import engine as eng  # noqa: E402
import virtual_factory as vf  # noqa: E402


def factory(machines=4):
    args = argparse.Namespace(server="http://127.0.0.1:1", api_key="x" * 20, machines=machines,
                              report=30, duration=0, seed=3, no_cli=True)
    return vf.Factory(args)


class Clock:
    """Drives one machine at 1 s ticks."""

    def __init__(self, m, t=1000):
        self.m, self.t = m, t

    def run(self, seconds, neighbour=0.0):
        for _ in range(seconds):
            self.m.tick(self.t, neighbour)
            self.t += 1
        return self.m.state

    def mode(self, mode, seconds, **kw):
        self.m.forced = (mode, 1e12)
        return self.run(seconds, **kw)


def powered_up(f, name):
    """Machine switched on from cold, so the inrush mask applies as on a real start."""
    m = f.machines[name]
    c = Clock(m)
    c.mode("off", 6)
    return m, c


class PortTests(unittest.TestCase):
    def test_threshold_port_matches_firmware_tests(self):
        t, _ = vf.compute_thresholds((0.1, 5), (4, 30), (7, 270))  # same as test_core.cpp
        self.assertAlmostEqual(t.off_amps, 1.66, places=2)
        self.assertAlmostEqual(t.work_mg, 90, places=1)
        t, msg = vf.compute_thresholds((0.1, 5), (4, 60), (9, 65))
        self.assertEqual(t.work_mg, 0)
        self.assertIn("using current", msg)
        self.assertIsNone(vf.compute_thresholds((0.1, 5), (0.2, 30), (7, 270))[0])

    def test_band_analyzer_separates_like_the_cpp(self):
        def tone(hz, rms, n=256, fs=800.0):
            return [rms * math.sqrt(2) * math.sin(2 * math.pi * hz * i / fs) for i in range(n)]
        zero = [0.0] * 256
        low = eng.analyze_bands([tone(15.625, 100), zero, zero], 800)
        mid = eng.analyze_bands([tone(25, 100), zero, zero], 800)
        high = eng.analyze_bands([tone(128.125, 100), zero, zero], 800)
        self.assertAlmostEqual(low["low"], 100, delta=6)
        self.assertLess(low["mid"] + low["high"], 8)
        self.assertAlmostEqual(mid["mid"], 100, delta=6)
        self.assertAlmostEqual(high["high"], 100, delta=6)
        self.assertTrue(low["shock"] and low["gated"] == 0)      # a pure low-band tone is floor shock
        self.assertFalse(mid["shock"])

    def test_hmac_vector_matches_firmware_and_server(self):
        body = b'{"device":"press-02","boot":7,"seq":42}'
        self.assertEqual(eng.sign("0123456789abcdef", body),
                         "f2b70053d009f2498bf38bdc066a845b839d88c33b483cd044fcb1c1dacd9327")

    def test_cycle_counter_ignores_masked_inrush(self):
        c, now, counted = eng.CycleCounter(), 0, 0
        for _ in range(3):
            now += 1000
            c.update(now, 30.0, False)
        for _ in range(12):
            for s in range(5):
                now += 1000
                counted += c.update(now, 9.5 if s < 2 else 5.0, True)
        self.assertTrue(10 <= counted <= 12, counted)
        self.assertTrue(4900 <= c.last_cycle_ms <= 5100)


class BehaviourTests(unittest.TestCase):
    def test_states_from_synthetic_signals(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        self.assertEqual(c.mode("work", 12), "ACTIVE")
        self.assertAlmostEqual(m.amps, m.work_a, delta=0.7)
        self.assertEqual(c.mode("idle", 45), "IDLE")      # 30 s grace, then IDLE
        self.assertEqual(c.mode("off", 8), "OFF")

    def test_grace_period_keeps_part_swaps_active_and_backdates_the_rest(self):
        f = factory()
        m, c = powered_up(f, "cnc-03")
        c.mode("work", 20)
        m.acc = m._blank()
        c.mode("idle", 12)                       # a 12 s part swap
        self.assertEqual(m.state, "ACTIVE")
        c.mode("work", 10)
        self.assertEqual(m.state, "ACTIVE")
        self.assertEqual(m.acc["idle_s"], 0)     # the swap stayed with production
        c.mode("idle", 45)                       # production really ends
        self.assertEqual(m.state, "IDLE")
        self.assertGreaterEqual(m.acc["idle_s"], 40)   # the 30 s of grace were credited as idle

    def test_inrush_does_not_count_as_work(self):
        f = factory()
        m, c = powered_up(f, "cnc-03")
        m.forced = ("idle", 1e12)
        seen = set()
        for _ in range(8):
            c.run(1)
            seen.add(m.state)
            self.assertLess(m.amps, 40)
        self.assertNotIn("ACTIVE", seen)
        self.assertGreater(m.engine.inrush_peak, 2 * m.idle_a)   # the surge is measured, not believed

    def test_every_start_is_measured(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        self.assertEqual(m.startup.starts, 0)
        c.mode("idle", 30)
        self.assertEqual(m.startup.starts, 1)
        self.assertGreater(m.startup.last_peak, 1.8 * m.idle_a)       # a 200 ms RMS window, not the instant peak
        self.assertTrue(500 <= m.startup.last_ramp_ms <= 4000, m.startup.last_ramp_ms)
        self.assertFalse(m.startup.last_timed_out)
        c.mode("off", 8)
        c.mode("idle", 30)
        self.assertEqual(m.startup.starts, 2)
        m.report(c.t)
        rec = m.outbox[-1][1]
        self.assertEqual((rec["starts"], rec["ramp_timeout"]), (2, False))
        self.assertGreater(rec["inrush_peak_a"], 1.8 * m.idle_a)

    def test_startup_forensics_port_matches_the_cpp_cases(self):
        sf = eng.StartupForensics()
        for i in range(8):
            sf.update(i * 520, 0.0, 3.5, 1.4, 0.9)
        closed = False
        for i in range(8, 60):
            closed = sf.update(i * 520, 10.5, 3.5, 1.4, 0.9) or closed
        self.assertTrue(closed and sf.last_timed_out and sf.last_ramp_ms == 15000)
        running = eng.StartupForensics()
        for i in range(40):
            self.assertFalse(running.update(i * 520, 3.5, 3.5, 1.4, 0.9))
        self.assertEqual(running.starts, 0)

    def test_vfd_harmonics_do_not_confuse_the_states(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        vf.handle(f, "vfd lathe")
        self.assertEqual(c.mode("work", 20), "ACTIVE")
        self.assertEqual(c.mode("idle", 45), "IDLE")

    def test_floor_shock_never_wakes_a_stopped_machine(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        vf.handle(f, "shock lathe 400")            # a 0.4 g press next door
        naive_wrong = 0
        for _ in range(120):
            c.run(1)
            self.assertEqual(m.state, "OFF")
            # the old single threshold (calibrated work level, about 80 mg on total vibration) would fire
            naive_wrong += math.sqrt(sum(b * b for b in m.bands)) > math.sqrt(m.idle_mg * m.work_mg)
        self.assertGreater(naive_wrong, 20)

    def test_detach_unplug_and_dropout(self):
        f = factory()
        m, c = powered_up(f, "press-02")
        c.mode("idle", 15)
        vf.handle(f, "detach press")
        self.assertEqual(c.run(10), "DETACHED")
        vf.handle(f, "attach press")
        self.assertEqual(c.run(45), "IDLE")
        vf.handle(f, "unplug press")
        m.forced = ("work", 1e12)
        self.assertEqual(c.run(30), "OFF")          # could be a neighbour at first
        self.assertEqual(c.run(70), "FAULT")        # a minute of vibration with no current
        vf.handle(f, "dropout press 60")
        self.assertGreater(m.dropout_until, 0)
        m.report(100)
        m.report(130)
        f.flush(110)
        self.assertEqual(len(m.outbox), 2)          # buffered while Wi-Fi is down

    def test_cycles_are_counted_and_slow_cycles_show(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        c.mode("work", 40)
        n0 = m.cycles.count
        c.run(300)
        self.assertTrue(9 <= m.cycles.count - n0 <= 11, m.cycles.count - n0)    # 30 s cycle
        self.assertAlmostEqual(m.cycles.last_cycle_ms, 30000, delta=1100)
        vf.handle(f, "slowcycle lathe 50")
        c.run(200)
        self.assertGreater(m.cycles.last_cycle_ms, 40000)

    def test_stall_and_dry_run_flags(self):
        f = factory()
        m, c = powered_up(f, "cnc-03")
        c.mode("work", 20)
        self.assertEqual(m.faults.flags(), 0)
        vf.handle(f, "stall cnc")
        c.run(8)
        self.assertEqual(m.faults.flags() & eng.FLT_MOTOR_STALL_JAM, eng.FLT_MOTOR_STALL_JAM)
        vf.handle(f, "heal cnc")
        c.mode("work", 12)
        self.assertEqual(m.faults.flags(), 0)
        vf.handle(f, "dry cnc")
        c.run(25)
        self.assertEqual(m.faults.flags(), eng.FLT_GHOST_ACTIVE_DRY_RUN)
        vf.handle(f, "heal cnc")
        c.mode("work", 12)
        self.assertEqual(m.faults.flags(), 0)

    def test_setup_and_abandoned_idle(self):
        f = factory()
        m, c = powered_up(f, "drill-04")
        c.mode("idle", 45)
        vf.handle(f, "setup drill 20")
        c.run(150)
        self.assertEqual(m.attend, eng.AttendanceTracker.SETUP)
        self.assertGreater(m.acc["setup_s"], 20)
        vf.handle(f, "abandon drill 30")
        m.attendance.stamps = []
        m.attendance.quiet_since = int(c.t * 1000)
        c.run(590)
        self.assertEqual(m.attend, eng.AttendanceTracker.NONE)
        c.run(60)
        self.assertEqual(m.attend, eng.AttendanceTracker.ABANDONED)
        self.assertGreaterEqual(m.acc["abandoned_s"], 600)       # backdated to the last sign of life
        rec = None
        m.report(c.t)
        rec = m.outbox[-1][1]
        self.assertEqual(rec["idle_sub"], "IDLE_ABANDONED")

    def test_calibration_command(self):
        f = factory()
        m, c = powered_up(f, "drill-04")
        for cmd in ("cal_off", "cal_idle", "cal_active"):
            m.command(cmd, c.t)
            c.run(25)
        self.assertTrue(m.cal_msg.startswith("saved"), m.cal_msg)
        self.assertGreater(m.model["on_amps"], 0.3)
        self.assertEqual(c.mode("work", 15), "ACTIVE")

    def test_bad_cli_input(self):
        f = factory()
        for line in ("idle", "idle nosuch", "frobnicate lathe"):
            with self.assertRaises(ValueError):
                vf.handle(f, line)


class SlowTests(unittest.TestCase):
    def test_bearing_wear_drift_is_flagged_only_after_it_persists(self):
        f = factory()
        m, c = powered_up(f, "lathe-01")
        c.mode("work", 1500)                         # 25 min of healthy work: learns its baseline
        m.cut_always = True
        self.assertEqual(m.faults.flags(), 0)
        vf.handle(f, "wear lathe 40")
        c.run(120)
        self.assertEqual(m.faults.flags() & eng.FLT_TOOL_BEARING_WEAR, 0)   # not on a blip
        c.run(1500)
        self.assertEqual(m.faults.flags() & eng.FLT_TOOL_BEARING_WEAR, eng.FLT_TOOL_BEARING_WEAR)

    def test_idle_anomaly_from_a_bearing_spike(self):
        f = factory()
        m, c = powered_up(f, "drill-04")
        vf.handle(f, "spike drill")
        c.mode("idle", 120)
        self.assertEqual(m.state, "IDLE")
        self.assertTrue(m.anomaly)


class ContractTests(unittest.TestCase):
    """The record the simulator posts must pass the real server's validator."""

    def test_record_passes_server_validate(self):
        path = os.path.join(HERE, "..", "server", "app.py")
        spec = importlib.util.spec_from_file_location("server_app", path)
        app = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(app)
        f = factory()
        m, c = powered_up(f, "press-02")
        c.mode("work", 30)
        m.report(c.t)
        rec = m.outbox[-1][1]
        clean = app.validate({**rec, "age_s": 0})
        self.assertEqual(clean["state"], "ACTIVE")
        for key in ("vib_low_hz", "vib_mid_hz", "vib_high_hz", "cycle_count", "last_cycle_ms",
                    "conf", "flags", "setup_s", "abandoned_s", "idle_sub", "heap_free", "uptime_s",
                    "reset_reason"):
            self.assertIn(key, rec)
        self.assertEqual(rec["v"], 3)
        self.assertEqual(set(eng.FAULT_NAMES.values()), set(app.FLAG_NAMES.values()))
        self.assertEqual(eng.STATE_NAMES, vf.STATES)


if __name__ == "__main__":
    unittest.main()
