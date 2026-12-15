"""The 12 machine profiles through the simulator's full machine model (CT waveform, accelerometer
FFT, classifier, profile runtime). No server needed:  python3 -m unittest -v sim/test_profile_machines.py

[SIMULATED] Everything here is synthetic physics; nothing was measured on a physical ESP32-S3."""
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


def fleet(ids):
    args = argparse.Namespace(server="http://127.0.0.1:1", api_key="x" * 20, machines=4, report=30,
                              duration=0, seed=3, no_cli=True, profiles=ids)
    return vf.Factory(args)


class Clock:
    def __init__(self, m, t=1000):
        self.m, self.t = m, t

    def run(self, seconds):
        for _ in range(seconds):
            self.m.tick(self.t, 0.0)
            self.t += 1
        return self.m.state

    def mode(self, mode, seconds):
        self.m.forced = (mode, 1e12)
        return self.run(seconds)


def one(pid, warm=True):
    f = fleet(pid)
    m = next(iter(f.machines.values()))
    c = Clock(m)
    if warm:
        c.mode("off", 12)       # cold start: the inrush mask applies as on a real start
    return f, m, c


class Schema(unittest.TestCase):
    def test_simulator_reads_the_shared_profile_file(self):
        self.assertEqual(len(eng.PROFILE_ORDER), 12)
        self.assertEqual(eng.PROFILE_ORDER, [p["id"] for p in eng.PROFILE_DOC["profiles"]])
        for pid in eng.PROFILE_ORDER:
            self.assertIn(pid, vf.PROFILES, pid)

    def test_every_profile_calibrates_and_runs(self):
        f = fleet("all")
        self.assertEqual(len(f.machines), 12)
        for name, m in f.machines.items():
            c = Clock(m)
            c.mode("off", 12)
            self.assertEqual(m.state, "OFF", name)
            self.assertEqual(c.mode("work", 100), "ACTIVE", name)
            c.mode("idle", 150)
            self.assertEqual(m.state, "IDLE", name)

    def test_unknown_profile_is_refused(self):
        with self.assertRaises(SystemExit):
            fleet("TOASTER")

    def test_iso_velocity_of_a_known_sine(self):
        # 100 mg RMS at 50 Hz is 3.12 mm/s RMS: ISO 20816-3 zone C for a rigid machine (2.8 to 4.5)
        n = 256
        a = [100 * math.sqrt(2) * math.sin(2 * math.pi * 50 * k / 800) for k in range(n)]
        vb = eng.analyze_bands([a, [0.0] * n, [0.0] * n], 800.0)
        self.assertAlmostEqual(vb["vel"], eng.velocity_mm_s(100, 50), delta=0.15)
        self.assertEqual(eng.iso_zone(vb["vel"], "RIGID"), "C")
        self.assertEqual(eng.iso_zone(vb["vel"], "FLEXIBLE"), "B")
        self.assertEqual(eng.iso_zone(vb["vel"], "NA"), "")
        for v, zone in ((1.0, "A"), (1.4, "B"), (2.8, "C"), (4.5, "D")):
            self.assertEqual(eng.iso_zone(v, "RIGID"), zone)


class InjectionMolder(unittest.TestCase):
    def test_heater_cycles_without_platen_shock_are_not_production(self):
        f, m, c = one("INJECTION_MOLDER")
        c.mode("idle", 400)
        self.assertEqual(m.state, "IDLE")
        self.assertEqual(m.prof.count(), 0)
        self.assertEqual(m.acc["active_s"], 0.0)
        self.assertGreater(m.acc["idle_s"], 390)
        # the heater current is large but it is tagged, not production: all idle energy is heater energy
        self.assertGreater(m.prof.heater_ws, 0)
        self.assertAlmostEqual(m.prof.heater_ws / 3600.0, m.acc["idle_wh"], delta=0.02 * m.acc["idle_wh"])
        c.mode("work", 300)
        self.assertEqual(m.state, "ACTIVE")
        self.assertEqual(m.prof.count(), 10)       # one platen movement every 30 s
        heater = m.prof.heater_ws
        c.run(100)
        self.assertEqual(m.prof.heater_ws, heater)  # heaters while producing are not waste
        m.report(c.t)
        rec = m.outbox[-1][1]
        self.assertEqual(rec["profile"], "INJECTION_MOLDER")
        self.assertGreater(rec["heater_wh"], 0)


class PunchPress(unittest.TestCase):
    def test_exact_strokes_despite_flat_flywheel_current(self):
        f, m, c = one("MECHANICAL_PUNCH_PRESS")
        c.mode("idle", 15)
        for spm in (40, 60, 100):
            m.spm = float(spm)
            c.mode("off", 4)
            c.mode("idle", 14)
            c.mode("work", 0)
            n0, t0 = m.prof.count(), m.truth["strokes"]
            amps = []
            for _ in range(150):
                c.run(1)
                amps.append(m.amps)
            self.assertEqual(m.state, "ACTIVE")
            self.assertEqual(m.prof.count() - n0, m.truth["strokes"] - t0, f"{spm} SPM")
            self.assertEqual(m.truth["strokes"] - t0, round(150 * spm / 60), f"{spm} SPM")
            self.assertLess(max(amps) - min(amps), 0.6)       # the current really is flat
        self.assertEqual(m.faults.flags() & eng.FLT_DOUBLE_HIT, 0)

    def test_stops_when_the_strokes_stop(self):
        f, m, c = one("MECHANICAL_PUNCH_PRESS")
        c.mode("work", 40)
        self.assertEqual(m.state, "ACTIVE")
        c.mode("idle", 40)
        self.assertEqual(m.state, "IDLE")        # flywheel still turning at the same current
        self.assertEqual(m.state_label(), "IDLE")


class Welder(unittest.TestCase):
    def test_arc_on_percentage_from_current_alone(self):
        f, m, c = one("WELDER_ARC_MIG_TIG")
        self.assertTrue(m.prof.ct_only())
        c.mode("idle", 10)
        m.prof.arcs.reset()
        m.truth.update(arc_s=0.0, powered_s=0.0, beads=0)
        start = c.t
        c.mode("work", 600)
        truth_pct = 100 * m.truth["arc_s"] / m.truth["powered_s"]
        self.assertGreater(truth_pct, 30)
        self.assertLess(truth_pct, 80)
        self.assertAlmostEqual(m.prof.arcs.arc_on_pct(), truth_pct, delta=0.6)
        beads = [(a, b) for a, b in m._beads if a >= start and b <= c.t]
        self.assertEqual(m.prof.arcs.beads, len(beads))
        self.assertEqual(m.state_label(), "ARC_ON" if m.state == "ACTIVE" else "ARC_OFF")
        # the accelerometer plays no part: no vibration reaches the features at all
        f_now = m.features.get()
        self.assertEqual((f_now[eng.F_VLOW], f_now[eng.F_VMID], f_now[eng.F_VHIGH]), (0.0, 0.0, 0.0))
        m.report(c.t)
        rec = m.outbox[-1][1]
        self.assertGreater(rec["arc_s"], 0)
        self.assertEqual(rec["iso_zone"], "")

    def test_a_changed_welding_current_is_followed(self):
        f, m, c = one("WELDER_ARC_MIG_TIG")
        c.mode("idle", 10)
        m.work_a = 30.0                     # the welder is turned down to 30 A
        m.prof.arcs.reset()
        m.truth.update(arc_s=0.0, powered_s=0.0)
        c.mode("work", 400)
        truth_pct = 100 * m.truth["arc_s"] / m.truth["powered_s"]
        self.assertAlmostEqual(m.prof.arcs.arc_on_pct(), truth_pct, delta=1.5)


class PumpBlower(unittest.TestCase):
    def test_iso_zone_and_dry_run_cavitation(self):
        f, m, c = one("PUMP_BLOWER")
        c.mode("work", 90)
        self.assertEqual(m.faults.flags(), 0)
        m.report(c.t)
        rec = m.outbox[-1][1]
        self.assertGreater(rec["vel_rms_mm_s"], 0.5)
        self.assertEqual(rec["iso_zone"], eng.iso_zone(rec["vel_rms_mm_s"], "RIGID"))
        healthy_vel = rec["vel_rms_mm_s"]
        vf.handle(f, "cavitate pump-blower 5")
        c.run(25)
        self.assertEqual(m.faults.flags() & eng.FLT_DRY_RUN_CAVITATION, eng.FLT_DRY_RUN_CAVITATION)
        m.report(c.t)
        self.assertGreater(m.outbox[-1][1]["vel_rms_mm_s"], healthy_vel)
        self.assertEqual(m.outbox[-1][1]["flags"] & 8, 8)
        vf.handle(f, "heal pump-blower")
        c.mode("work", 20)
        self.assertEqual(m.faults.flags(), 0)

    def test_no_cavitation_alarm_on_other_profiles(self):
        f, m, c = one("CNC_LATHE")
        c.mode("work", 40)
        m.fault_mode = "cavitate"
        c.run(30)
        self.assertEqual(m.faults.flags() & eng.FLT_DRY_RUN_CAVITATION, 0)   # rule not enabled there


class AirCompressor(unittest.TestCase):
    def test_load_unload_labels_and_night_leak(self):
        f, m, c = one("AIR_COMPRESSOR")
        c.mode("work", 20)
        self.assertEqual(m.state_label(), "LOADED")
        c.mode("idle", 80)
        self.assertEqual(m.state_label(), "UNLOADED")
        self.assertEqual(eng.profile("AIR_COMPRESSOR")["labels"]["ACTIVE"], "LOADED")
        # a leak keeps it loading although nobody asked for air (the factory is at lunch)
        f.lunch_until = 1e12
        vf.handle(f, "leak air-compressor")      # also hands the machine back to its own cycle
        loaded = 0
        for _ in range(600):
            c.run(1)
            loaded += m.state == "ACTIVE"
        self.assertGreater(loaded, 0.25 * 600)
        self.assertLess(loaded, 0.6 * 600)         # about 40%: the leak's duty cycle
        vf.handle(f, "noleak air-compressor")
        self.assertFalse(m.leak)


class PowerLoom(unittest.TestCase):
    def test_stops_are_counted_from_the_state_rhythm(self):
        f, m, c = one("POWER_LOOM")
        for _ in range(3):
            c.mode("work", 30)
            c.mode("idle", 30)
        self.assertEqual(m.prof.count(), 3)
        self.assertEqual(m.state_label(), "STOPPED")


class ProfileSwitching(unittest.TestCase):
    def test_server_command_switches_the_profile(self):
        f = fleet("CNC_LATHE")
        m = next(iter(f.machines.values()))
        c = Clock(m)
        c.mode("off", 12)
        m.command("profile:PUMP_BLOWER", c.t)
        self.assertEqual(m.pid, "PUMP_BLOWER")
        self.assertIn("PUMP_BLOWER", m.cal_msg)
        self.assertEqual(c.mode("work", 60), "ACTIVE")
        m.command("profile:TOASTER", c.t)
        self.assertEqual(m.pid, "PUMP_BLOWER")
        self.assertIn("unknown", m.cal_msg)
        m.command("cal_off", c.t)
        c.run(m._cal_s() + 5)
        self.assertTrue(m.cal_msg.startswith("OFF done"), m.cal_msg)

    def test_legacy_machines_still_run_the_generic_engine(self):
        args = argparse.Namespace(server="http://127.0.0.1:1", api_key="x" * 20, machines=4, report=30,
                                  duration=0, seed=3, no_cli=True)
        f = vf.Factory(args)
        for m in f.machines.values():
            self.assertEqual(m.pid, "GENERIC")
            m.report(1000)
            self.assertNotIn("profile", m.outbox[-1][1])


class Contract(unittest.TestCase):
    def test_every_profile_report_passes_the_server_validation(self):
        spec = importlib.util.spec_from_file_location("srv_app", os.path.join(HERE, "..", "server", "app.py"))
        sys.path.insert(0, os.path.join(HERE, "..", "server"))
        app = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(app)
        f = fleet("all")
        for name, m in f.machines.items():
            c = Clock(m)
            c.mode("off", 12)
            c.mode("work", 40)
            m.report(c.t)
            rec = m.outbox[-1][1]
            clean = app.validate({**rec, "age_s": 0})
            self.assertEqual(clean["profile"], m.pid, name)
            self.assertIn(clean["state"], vf.STATES, name)
            self.assertEqual(rec["v"], 3)


if __name__ == "__main__":
    unittest.main()
