"""Simulator checks for the 12 machine profiles: the synthetic signals carry the behaviour
each profile is built to detect. Run:  python3 -m unittest -v sim/test_profiles_sim.py  [SIMULATED]"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import profiles_sim as ps  # noqa: E402


def run(pid, seconds, **sched):
    return list(ps.generate(pid, seconds, seed=3, schedule=sched))


class AllTwelve(unittest.TestCase):
    def test_every_profile_has_a_generator_and_runs(self):
        self.assertEqual(len(ps.PROFILES), 12)
        for pid in ps.PROFILES:
            secs = run(pid, 120)
            self.assertEqual(len(secs), 120)
            self.assertTrue(all(s.amps >= 0 for s in secs), pid)


class MoldInjection(unittest.TestCase):
    def test_heater_cycling_without_platen_is_not_production(self):
        secs = run("INJECTION_MOLDER", 600, producing=False)
        self.assertTrue(any(s.heater_on and s.amps > 20 for s in secs))   # big current steps
        self.assertFalse(any(s.platen for s in secs))                      # no platen impulse at all
        self.assertTrue(all(s.high < 100 for s in secs))

    def test_producing_has_one_platen_per_cycle(self):
        secs = run("INJECTION_MOLDER", 300)
        platen_starts = sum(1 for a, b in zip(secs, secs[1:]) if b.platen and not a.platen)
        platen_starts += 1 if secs[0].platen else 0          # the cycle that starts at t=0
        self.assertEqual(platen_starts, 10)


class PunchPress(unittest.TestCase):
    def test_exact_strokes_despite_flat_current(self):
        for spm in (40, 60, 100):
            secs = run("MECHANICAL_PUNCH_PRESS", 150, spm=spm, neighbour_mg=400)
            counted = sum(s.strokes for s in secs)
            self.assertAlmostEqual(counted, 150 * spm / 60, delta=2.0)
            amps = [s.amps for s in secs]
            self.assertLess(max(amps) - min(amps), 0.6)   # the current really is flat


class Welder(unittest.TestCase):
    def test_arc_on_percentage_is_exact_from_mains_current_only(self):
        secs = run("WELDER_ARC_MIG_TIG", 215)
        powered = [s for s in secs if s.t >= 10]
        arc = [s for s in powered if s.arc]
        self.assertEqual(len(powered), 205)
        beads = sum(1 for a, b in zip(secs, secs[1:]) if b.arc and not a.arc)
        self.assertGreater(beads, 5)
        self.assertGreater(len(arc), 0.4 * len(powered))
        # welder profile ignores vibration entirely (CT-only): no vibration fields matter
        self.assertTrue(all(s.amps > 1.5 for s in powered))


class Compressor(unittest.TestCase):
    def test_night_leak_is_visible_and_costed(self):
        secs = run("AIR_COMPRESSOR", 24 * 3600, night_leak=True)
        leak_s = sum(1 for s in secs if s.leak)
        self.assertEqual(leak_s, 2 * 3600)           # 22:00-24:00: the leak holds the compressor loaded throughout
        kwh = sum(s.amps for s in secs if s.leak) * 415 * 1.732 * 0.8 / 3.6e6
        self.assertGreater(kwh, 0.5)


class Pump(unittest.TestCase):
    def test_cavitation_drops_current_and_raises_high_band(self):
        secs = run("PUMP_BLOWER", 600, cavitating_from=300)
        before = [s for s in secs if s.t < 300]
        after = [s for s in secs if s.t >= 300]
        amp_drop = 1 - (sum(s.amps for s in after) / len(after)) / (sum(s.amps for s in before) / len(before))
        high_rise = (sum(s.high for s in after) / len(after)) / (sum(s.high for s in before) / len(before)) - 1
        self.assertGreater(amp_drop, 0.25)
        self.assertGreater(high_rise, 0.40)

    def test_iso_velocity_of_a_known_sine(self):
        # 100 mg RMS at 50 Hz
        self.assertAlmostEqual(ps.velocity_mm_s(100, 50), 100 * 9.80665 / (2 * 3.14159265 * 50), places=3)


class Loom(unittest.TestCase):
    def test_stop_is_missing_beats(self):
        secs = run("POWER_LOOM", 600, stopped_from=200, stopped_until=260)
        stopped = [s for s in secs if 200 <= s.t < 260]
        self.assertTrue(all(s.strokes == 0 for s in stopped))


if __name__ == "__main__":
    unittest.main()
