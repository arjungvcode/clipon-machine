"""Run from the server folder:  python3 -m unittest -v"""
import base64
import json
import os
import subprocess
import sys
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import app
import profiles
from test_app import FACTORY, OPEN, Fake, at, make, rec

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TWELVE = ["CNC_LATHE", "CNC_VMC", "MANUAL_LATHE_MILL", "MECHANICAL_PUNCH_PRESS", "HYDRAULIC_PRESS",
          "INJECTION_MOLDER", "WELDER_ARC_MIG_TIG", "AIR_COMPRESSOR", "BANDSAW_GRINDER", "POWER_LOOM",
          "PUMP_BLOWER", "PACKAGING_CONVEYOR"]


def pick(fleet, device="press-01"):
    return next(x for x in fleet["machines"] if x["device"] == device)


def with_profile(pid, device="press-01", **env):
    factory = json.loads(json.dumps(FACTORY))
    factory["machines"].setdefault(device, {"name": device})["profile"] = pid
    cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20, "DASHBOARD_PASSWORD": "password1",
                      **env}, factory=factory)
    m = app.Monitor(cfg, Fake())
    OPEN.append(m)
    return m


def kpi(machine, key):
    return next(k for k in machine["kpis"] if k["key"] == key)


class Schema(unittest.TestCase):
    def test_twelve_profiles_and_firmware_header_in_step(self):
        self.assertEqual(profiles.ORDER, TWELVE)
        res = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "gen_machine_profiles.py"), "--check"],
                             capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        with open(os.path.join(ROOT, "firmware", "monitor", "machine_profiles.h"), encoding="utf-8") as fh:
            header = fh.read()
        for pid in TWELVE:
            self.assertIn(f'{{"{pid}"', header)

    def test_required_fields(self):
        for pid in TWELVE:
            p = profiles.get(pid)
            self.assertIn(p["accel_range_g"], (4, 8, 16))
            self.assertGreater(p["recommended_rb_ohms"], 0)
            self.assertGreater(len(p["mounting_guide"]), 20)
            self.assertIn(p["cycle_mode"], ("NONE", "CURRENT_PULSE", "ACCEL_IMPACT", "PERIODIC_SHOCK",
                                            "ARC_BURST", "RHYTHM_TICK"))
            self.assertIn(p["iso_group"], ("RIGID", "FLEXIBLE", "NA"))
            for k in ("w_i_rms", "w_i_std", "w_i_crest", "w_vib_low", "w_vib_mid", "w_vib_high",
                      "idle_grace_s", "inrush_mask_s", "setup_knock_min_g", "abandoned_idle_min",
                      "min_cycle_ms", "cycle_threshold_ratio"):
                self.assertIn(k, p)
        w = profiles.get("WELDER_ARC_MIG_TIG")
        self.assertEqual((w["w_vib_low"], w["w_vib_mid"], w["w_vib_high"]), (0, 0, 0))   # CT-only
        self.assertEqual(profiles.label(profiles.get("AIR_COMPRESSOR"), "ACTIVE"), "LOADED")
        self.assertEqual(profiles.label(profiles.get("AIR_COMPRESSOR"), "IDLE"), "UNLOADED")
        self.assertEqual(profiles.label(w, "IDLE"), "ARC_OFF")
        self.assertIn("heater_trap_filter", profiles.get("INJECTION_MOLDER")["rules"])
        self.assertIn("dry_run_cavitation", profiles.get("PUMP_BLOWER")["rules"])

    def test_wizard_text_for_every_profile(self):
        for pid in profiles.ORDER + ["GENERIC"]:
            pub = profiles.public(profiles.get(pid))
            self.assertEqual(set(pub["cal_hint"]), {"OFF", "IDLE", "ACTIVE"}, pid)
            self.assertTrue(all(len(v) > 10 for v in pub["cal_hint"].values()), pid)
            self.assertGreaterEqual(pub["cal_step_s"], 20)
        with open(os.path.join(ROOT, "server", "dashboard.html"), encoding="utf-8") as fh:
            page = fh.read()
        for marker in ("Setup wizard", "/api/profiles", "/profile`", "m.kpis", "state_label"):
            self.assertIn(marker, page)

    def test_iso_zones(self):
        self.assertEqual([profiles.iso_zone(v, "RIGID") for v in (1.0, 1.4, 2.8, 4.4, 4.5)],
                         ["A", "B", "C", "C", "D"])
        self.assertEqual([profiles.iso_zone(v, "FLEXIBLE") for v in (2.2, 4.0, 7.0, 7.2)],
                         ["A", "B", "C", "D"])
        self.assertIsNone(profiles.iso_zone(3.0, "NA"))

    def test_payload_validation(self):
        r = app.validate(rec(1, profile="PUMP_BLOWER", iso_zone="B", vel_rms_mm_s=2.1, arc_s=4,
                             heater_wh=1.5, flags=24))
        self.assertEqual((r["profile"], r["iso_zone"], r["flags"]), ("PUMP_BLOWER", "B", 24))
        for bad in ({"profile": "TOASTER"}, {"iso_zone": "E"}, {"vel_rms_mm_s": -1}, {"arc_s": "x"}):
            with self.assertRaises(ValueError, msg=bad):
                app.validate(rec(1, **bad))
        with self.assertRaises(ValueError):
            app.Config({}, factory={**FACTORY, "machines": {"m1": {"profile": "TOASTER"}}})


class Wizard(unittest.TestCase):
    def test_profile_is_sent_to_the_device_and_confirmed(self):
        m, _ = make()
        t = at(10)
        m.ingest(rec(1), now=t + 30)
        self.assertEqual(pick(m.fleet(now=t + 31))["profile"], "GENERIC")
        m.set_profile("press-01", "MECHANICAL_PUNCH_PRESS")
        f = pick(m.fleet(now=t + 32))
        self.assertEqual((f["profile"], f["profile_pending"]), ("MECHANICAL_PUNCH_PRESS", True))
        self.assertEqual(m.take_command("press-01"), "profile:MECHANICAL_PUNCH_PRESS")
        m.ingest(rec(2, profile="MECHANICAL_PUNCH_PRESS"), now=t + 60)
        f = pick(m.fleet(now=t + 61))
        self.assertFalse(f["profile_pending"])
        self.assertEqual(f["state_label"], "IDLE")
        with self.assertRaises(ValueError):
            m.set_profile("press-01", "TOASTER")
        with self.assertRaises(KeyError):
            m.set_profile("nobody", "CNC_LATHE")
        with self.assertRaises(ValueError):
            m.set_command("press-01", "profile:TOASTER")

    def test_factory_json_profile_wins(self):
        m = with_profile("AIR_COMPRESSOR")
        t = at(10)
        m.ingest(rec(1, "ACTIVE", profile="CNC_LATHE"), now=t + 30)
        f = pick(m.fleet(now=t + 31))
        self.assertEqual((f["profile"], f["state_label"]), ("AIR_COMPRESSOR", "LOADED"))


class Kpis(unittest.TestCase):
    def test_welder_arc_on_and_weld_count(self):
        m = with_profile("WELDER_ARC_MIG_TIG")
        t = at(10)
        for i in range(20):   # 10 min powered, 3 min of arc, 12 beads
            m.ingest(rec(1 + i, "ACTIVE", active_s=30, idle_s=0, arc_s=9.0, cycle_count=1 if i % 5 < 3 else 0),
                     now=t + 30 * (i + 1))
        f = pick(m.fleet(now=t + 601))
        self.assertEqual(kpi(f, "arc")["text"], "30%")
        self.assertEqual(kpi(f, "welds")["value"], 12)
        self.assertEqual(f["state_label"], "ARC_ON")

    def test_compressor_duty_and_night_leak(self):  # noqa: C901
        m = with_profile("AIR_COMPRESSOR")
        day = at(10, day=14)
        for i in range(20):   # day shift: 60% loaded
            loaded = i % 5 < 3
            m.ingest(rec(1 + i, "ACTIVE" if loaded else "IDLE", active_s=30 if loaded else 0,
                         idle_s=0 if loaded else 30, active_wh=60 if loaded else 0, idle_wh=0 if loaded else 15),
                     now=day + 30 * (i + 1))
        night = at(2, day=15)   # plant closed: 10 min loaded = 1 kWh of leaks
        for i in range(20):
            m.ingest(rec(100 + i, "ACTIVE" if i < 10 else "IDLE", active_s=30 if i < 10 else 0,
                         idle_s=0 if i < 10 else 30, active_wh=100 if i < 10 else 0, idle_wh=0 if i < 10 else 15),
                     now=night + 30 * (i + 1))
        for i in range(20):
            m.ingest(rec(200 + i, "ACTIVE" if i % 5 < 3 else "IDLE", active_s=30 if i % 5 < 3 else 0,
                         idle_s=0 if i % 5 < 3 else 30), now=at(10) + 30 * (i + 1))
        f = pick(m.fleet(now=at(10) + 601))
        self.assertEqual(kpi(f, "duty")["text"], "60% loaded")
        # Night energy (1 kWh) over the observed span, scaled to 30 days, priced at 9/kWh.
        # The span is the data we have (at least one day), so the expected figure is computed the same way.
        leak = kpi(f, "leak")["value"]
        first = min(t for t in (day + 30, night + 30))
        span = max(1.0, ((at(10) + 600) - first) / 86400)
        span = min(7.0, span)
        self.assertAlmostEqual(leak, 1.0 * (30 / span) * 9, delta=0.02 * leak)
        self.assertEqual(kpi(f, "leak")["tone"], "warn")

    def test_molder_heater_waste(self):
        m = with_profile("INJECTION_MOLDER")
        t = at(10)
        for i in range(20):
            m.ingest(rec(1 + i, "IDLE", heater_wh=50.0), now=t + 30 * (i + 1))   # 1 kWh of heater-only idle
        f = pick(m.fleet(now=t + 601))
        self.assertAlmostEqual(kpi(f, "heater")["value"], 9.0)
        self.assertIn("1.0 kWh", kpi(f, "heater")["text"])
        self.assertIn("oee", [k["key"] for k in f["kpis"]])

    def test_pump_iso_badge(self):
        m = with_profile("PUMP_BLOWER")
        t = at(10)
        m.ingest(rec(1, "ACTIVE", active_s=30, idle_s=0, vel_rms_mm_s=3.2, iso_zone="C"), now=t + 30)
        k = kpi(pick(m.fleet(now=t + 31)), "iso")
        self.assertEqual((k["text"], k["tone"]), ("Zone C · 3.2 mm/s RMS", "warn"))

    def test_loom_stops_per_hour_and_split(self):
        m = with_profile("POWER_LOOM")
        t = at(10)
        for i in range(120):   # 1 h: 50 min weaving with 30 stops, 10 min idle (4 setup, 6 abandoned)
            weaving = i < 100
            m.ingest(rec(1 + i, "ACTIVE" if weaving else "IDLE", active_s=30 if weaving else 0,
                         idle_s=0 if weaving else 30, cycle_count=1 if weaving and i % 10 < 3 else 0,
                         setup_s=12 if not weaving else 0, abandoned_s=18 if not weaving else 0),
                     now=t + 30 * (i + 1))
        f = pick(m.fleet(now=t + 3601))
        self.assertEqual(kpi(f, "stops")["text"], f"{30 / (50 / 60):.1f}")
        self.assertEqual(kpi(f, "split")["text"], "4 min setup · 6 min abandoned")
        self.assertEqual(f["state_label"], "STOPPED")

    def test_cnc_parts_cycle_vs_golden_and_oee(self):
        factory = json.loads(json.dumps(FACTORY))
        factory["machines"]["press-01"].update(profile="CNC_LATHE", target_cycle_s=100)
        cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20, "DASHBOARD_PASSWORD": "password1"},
                         factory=factory)
        m = app.Monitor(cfg, Fake())
        OPEN.append(m)
        t = at(10)
        for i in range(40):   # 20 min cutting, 10 parts: 120 s cycles against a 100 s golden cycle
            m.ingest(rec(1 + i, "ACTIVE", active_s=30, idle_s=0, cycle_count=1 if i % 4 == 0 else 0),
                     now=t + 30 * (i + 1))
        f = pick(m.fleet(now=t + 1201))
        self.assertEqual(kpi(f, "parts")["value"], 10)
        self.assertEqual((kpi(f, "cycle")["text"], kpi(f, "cycle")["tone"]), ("120.0 s vs 100.0 s golden", "warn"))
        self.assertAlmostEqual(kpi(f, "oee")["value"], 100 / 120, places=3)
        self.assertEqual(f["state_label"], "CUTTING")

    def test_new_fault_flags_alert(self):
        m, fake = make()
        t = at(10)
        m.ingest(rec(1, "ACTIVE", active_s=30, idle_s=0, flags=8), now=t + 30)
        m.ingest(rec(2, "ACTIVE", active_s=30, idle_s=0, flags=16), now=t + 60)
        self.assertIn("cavitation", fake.sent[0])
        self.assertIn("double hit", fake.sent[1])
        self.assertEqual(pick(m.fleet(now=t + 61))["flags"], ["DOUBLE_HIT"])


class Http(unittest.TestCase):
    def test_wizard_endpoints(self):
        mon, _ = make()
        mon.ingest(rec(1), now=at(10))
        server = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(mon))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        url = f"http://127.0.0.1:{server.server_port}"
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        auth = {"Authorization": "Basic " + base64.b64encode(b"a:password1").decode()}

        def call(path, data=None, headers=None):
            try:
                with opener.open(urllib.request.Request(url + path, data, headers or {}), timeout=5) as r:
                    return r.status, r.read()
            except urllib.error.HTTPError as e:
                return e.code, e.read()

        self.assertEqual(call("/api/profiles")[0], 401)
        status, body = call("/api/profiles", headers=auth)
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertEqual(data["order"], TWELVE)
        self.assertEqual(len(data["profiles"]), 13)
        self.assertIn("mounting_guide", data["profiles"][0])
        body = json.dumps({"profile": "PUMP_BLOWER"}).encode()
        self.assertEqual(call("/api/machines/press-01/profile", body, auth)[0], 403)   # no X-Requested-With
        hdr = {**auth, "X-Requested-With": "dashboard", "Content-Type": "application/json"}
        self.assertEqual(call("/api/machines/press-01/profile", body, hdr)[0], 200)
        self.assertEqual(call("/api/machines/press-01/profile", b'{"profile":"X"}', hdr)[0], 400)
        self.assertEqual(mon.take_command("press-01"), "profile:PUMP_BLOWER")


if __name__ == "__main__":
    unittest.main()
