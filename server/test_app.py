"""Run from the server folder:  python3 -m unittest -v"""
import base64
import json
import threading
import unittest
import urllib.error
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from zoneinfo import ZoneInfo

import app

TZ = ZoneInfo("Asia/Kolkata")
FACTORY = {
    "timezone": "Asia/Kolkata",
    "default": {"cost_per_hour": 600, "shifts": [
        {"name": "Day", "start": "09:00", "end": "18:00",
         "days": ["mon", "tue", "wed", "thu", "fri", "sat"], "breaks": [["13:00", "13:30"]]}]},
    "machines": {
        "press-01": {"name": "Press 1", "cost_per_hour": 1200},
        "cnc-03": {"name": "CNC 3", "shifts": [
            {"name": "Night", "start": "22:00", "end": "06:00", "days": ["tue"]}]},
    },
}


class Fake:
    def __init__(self):
        self.sent = []
        self.roles = []

    def send(self, text, role="default"):
        self.sent.append(text)
        self.roles.append(role)


def at(hour, minute=0, day=15):  # 15 Dec 2026 is a Tuesday
    return datetime(2026, 12, day, hour, minute, tzinfo=TZ).timestamp()


def rec(seq, state="IDLE", **over):
    r = {"device": "press-01", "boot": 1, "seq": seq, "age_s": 0, "off_s": 0,
         "idle_s": 0, "active_s": 0, "fault_s": 0, "detached_s": 0, "idle_wh": 0,
         "active_wh": 0, "amps": 6.0, "vib_mg": 40, "peak_hz": 25, "state": state,
         "anomaly": False, "rssi": -60, "fw": "2.1.0", "cal": "calibrated"}
    key = {"IDLE": "idle_s", "ACTIVE": "active_s", "OFF": "off_s", "FAULT": "fault_s",
           "DETACHED": "detached_s"}[state]
    r[key] = 30
    r["idle_wh"] = 9.0 if state == "IDLE" else 0
    r.update(over)
    return r


def make(**env):
    cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20,
                      "DASHBOARD_PASSWORD": "password1", **env}, factory=FACTORY)
    fake = Fake()
    monitor = app.Monitor(cfg, fake)
    OPEN.append(monitor)
    return monitor, fake


OPEN = []


def tearDownModule():
    for m in OPEN:
        m.db.close()


def feed(monitor, start, count, first_seq=1, state="IDLE", **over):
    for i in range(count):
        monitor.ingest(rec(first_seq + i, state, **over), now=start + 30 * (i + 1))


class ShiftTests(unittest.TestCase):
    def setUp(self):
        self.cfg = app.Config({}, factory=FACTORY)
        self.press = self.cfg.machine("press-01")

    def test_boundaries(self):
        self.assertFalse(self.press.paid(at(8, 59), TZ))
        self.assertTrue(self.press.paid(at(9, 0), TZ))
        self.assertTrue(self.press.paid(at(17, 59), TZ))
        self.assertFalse(self.press.paid(at(18, 0), TZ))
        self.assertFalse(self.press.paid(at(10, day=20), TZ))  # Sunday

    def test_break_is_inside_the_shift_but_not_paid(self):
        self.assertTrue(self.press.paid(at(12, 59), TZ))
        self.assertFalse(self.press.paid(at(13, 15), TZ))
        self.assertIsNotNone(self.press.shift_at(at(13, 15), TZ))
        self.assertTrue(self.press.paid(at(13, 30), TZ))

    def test_overnight_shift_belongs_to_its_start_day(self):
        cnc = self.cfg.machine("cnc-03")
        self.assertTrue(cnc.paid(at(23), TZ))           # Tue night
        self.assertTrue(cnc.paid(at(2, day=16), TZ))    # Wed early, still Tue's shift
        self.assertFalse(cnc.paid(at(2, day=15), TZ))   # Mon night: not scheduled
        _, start, end = cnc.shift_at(at(2, day=16), TZ)
        self.assertEqual(end - start, 8 * 3600)

    def test_unknown_device_gets_the_default(self):
        m = self.cfg.machine("lathe-09")
        self.assertEqual(m.cost_per_hour, 600)
        self.assertTrue(m.paid(at(10), TZ))


class RuleTests(unittest.TestCase):
    def test_idle_alert_fires_once_after_15_minutes(self):
        m, fake = make()
        feed(m, at(10), 29)
        self.assertEqual(fake.sent, [])
        feed(m, at(10) + 29 * 30, 20, first_seq=30)
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("Press 1: idle for 15 min", fake.sent[0])
        self.assertIn("₹300", fake.sent[0])  # 15 min at 1200/h

    def test_work_resets_the_idle_clock(self):
        m, fake = make()
        feed(m, at(10), 20)
        feed(m, at(10, 10), 1, first_seq=21, state="ACTIVE")
        feed(m, at(10, 10) + 30, 20, first_seq=22)
        self.assertEqual(fake.sent, [])
        self.assertEqual(len(m.events()), 2)

    def test_no_alert_outside_shift_or_on_sunday(self):
        m, fake = make()
        feed(m, at(20), 60)
        feed(m, at(10, day=20), 60, first_seq=100)
        self.assertEqual(fake.sent, [])
        self.assertEqual(m.events(days=10, now=at(23, day=20)), [])

    def test_break_excluded(self):
        m, fake = make()
        feed(m, at(12, 50), 60)  # 12:50-13:20, 10 paid min then lunch
        self.assertEqual(fake.sent, [])
        ev = m.events(now=at(14))
        self.assertEqual(len(ev), 1)
        self.assertAlmostEqual(ev[0]["seconds"], 10 * 60, delta=60)

    def test_only_time_inside_the_shift_counts(self):
        m, fake = make()
        feed(m, at(8, 40), 60)  # 08:40 to 09:10
        self.assertEqual(fake.sent, [])

    def test_tagging_silences_and_feeds_the_pareto(self):
        m, fake = make()
        feed(m, at(10), 10)
        ev = m.events(now=at(10, 6))[0]
        m.tag(ev["id"], "Tool Change")
        feed(m, at(10, 5), 40, first_seq=11)
        self.assertEqual(fake.sent, [])
        p = m.pareto(now=at(11))
        self.assertEqual(p["press-01"][0]["reason"], "Tool Change")
        self.assertAlmostEqual(p["press-01"][0]["seconds"], 50 * 30)
        with self.assertRaises(ValueError):
            m.tag(ev["id"], "Coffee")

    def test_snooze(self):
        m, fake = make()
        feed(m, at(10), 1)
        m.snooze("press-01", 60, now=at(10, 1))
        feed(m, at(10), 50, first_seq=2)
        self.assertEqual(fake.sent, [])
        with self.assertRaises(KeyError):
            m.snooze("nobody", 10)

    def test_duplicates_are_ignored(self):
        m, fake = make()
        for _ in range(60):
            m.ingest(rec(1), now=at(10))
        self.assertEqual(fake.sent, [])
        self.assertAlmostEqual(m.shift_totals("press-01", at(9), at(11))["idle"], 30)

    def test_backfilled_data_is_stored_but_does_not_alert(self):
        m, fake = make()
        for i in range(40):
            m.ingest(rec(i + 1, age_s=3600 - 30 * i), now=at(12))
        self.assertEqual(fake.sent, [])
        self.assertAlmostEqual(m.shift_totals("press-01", at(9), at(12))["idle"], 40 * 30)

    def test_heartbeat_offline_is_not_off(self):
        m, fake = make()
        feed(m, at(10), 1, state="OFF")
        machines = {x["device"]: x for x in m.fleet(now=at(10, 1))["machines"]}
        self.assertEqual(machines["press-01"]["state"], "OFF")
        machines = {x["device"]: x for x in m.fleet(now=at(10, 4))["machines"]}
        self.assertEqual(machines["press-01"]["state"], "OFFLINE")
        self.assertEqual(machines["cnc-03"]["state"], "OFFLINE")  # configured, never seen
        self.assertIsNone(machines["cnc-03"]["last_seen_s"])

    def test_offline_alert_once_and_only_in_paid_time(self):
        m, fake = make()
        feed(m, at(10), 1)
        m.check_offline(now=at(10, 10))
        m.check_offline(now=at(10, 11))
        self.assertEqual(len(fake.sent), 1)
        m2, fake2 = make()
        feed(m2, at(13, 0), 1)
        m2.check_offline(now=at(13, 20))  # lunch break
        self.assertEqual(fake2.sent, [])

    def test_fault_and_detach_reported_not_counted_as_idle(self):
        m, fake = make()
        feed(m, at(10), 40, state="FAULT")
        feed(m, at(10, 30), 10, first_seq=41, state="DETACHED")
        self.assertEqual(len(fake.sent), 2)
        self.assertIn("sensor fault", fake.sent[0])
        self.assertIn("fallen off", fake.sent[1])
        self.assertEqual(m.events(now=at(11)), [])
        self.assertEqual(m.shift_totals("press-01", at(9), at(11))["fault"], 50 * 30)

    def test_bad_input_rejected(self):
        for bad in (rec(1, device="<script>"), rec(1, amps=float("nan")),
                    rec(1, idle_s=-5), {**rec(1), "seq": "x"}, {**rec(1), "state": "OFFLINE"},
                    rec(1, rssi=5), rec(1, fw=7), []):
            with self.assertRaises(ValueError):
                app.validate(bad)
        old = {k: v for k, v in rec(1).items() if k not in ("detached_s", "rssi", "fw", "cal")}
        self.assertEqual(app.validate(old)["detached_s"], 0)  # v1 firmware still accepted

    def test_commands_round_trip(self):
        m, _ = make()
        feed(m, at(10), 1)
        self.assertIsNone(m.take_command("press-01"))
        m.set_command("press-01", "cal_idle")
        self.assertEqual(m.take_command("press-01"), "cal_idle")
        self.assertIsNone(m.take_command("press-01"))
        with self.assertRaises(ValueError):
            m.set_command("press-01", "rm -rf")
        with self.assertRaises(KeyError):
            m.set_command("ghost", "cal_off")


class DigestAndWearTests(unittest.TestCase):
    def test_end_of_shift_digest_once(self):
        m, fake = make()
        feed(m, at(9), 60, state="ACTIVE")
        feed(m, at(9, 30), 60, first_seq=61)
        evs = m.events(now=at(10))
        m.tag(evs[0]["id"], "No Material")
        self.assertEqual(m.send_digests(now=at(17, 59)), 0)
        self.assertEqual(m.send_digests(now=at(18, 2)), 1)
        self.assertEqual(m.send_digests(now=at(18, 4)), 0)
        text = fake.sent[-1]
        self.assertIn("End of shift", text)
        self.assertIn("Press 1: ", text)
        self.assertIn("idle 0.5 h (₹600)", text)
        self.assertIn("No Material 30 min", text)

    def test_wear_drift_above_baseline(self):
        m, fake = make()
        seq = 1
        for day in range(8, 15):  # a healthy week: 270 mg, 7 A while working
            for i in range(120):
                m.ingest(rec(seq, "ACTIVE", active_mg=270, active_amps=7, age_s=0),
                         now=at(10, day=day) + 30 * i)
                seq += 1
        self.assertEqual(m.check_wear(now=at(14, day=14)), {})
        for i in range(240):  # 2 h today at 360 mg: 33% up
            m.ingest(rec(seq, "ACTIVE", active_mg=360, active_amps=7.2), now=at(10) + 30 * i)
            seq += 1
        found = m.check_wear(now=at(12, 1))
        self.assertIn("press-01", found)
        self.assertIn("vibration 33% above", found["press-01"])
        self.assertEqual(sum("maintenance watch" in s for s in fake.sent), 1)
        m.check_wear(now=at(12, 30))
        self.assertEqual(sum("maintenance watch" in s for s in fake.sent), 1)  # once a day

    def test_wear_needs_enough_history(self):
        m, _ = make()
        for i in range(240):
            m.ingest(rec(i + 1, "ACTIVE", active_mg=900, active_amps=7), now=at(10) + 30 * i)
        self.assertEqual(m.check_wear(now=at(12, 1)), {})


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.monitor, _ = make()
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(self.monitor))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.auth = {"Authorization": "Basic " + base64.b64encode(b"a:password1").decode()}

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def call(self, path, data=None, headers=None):
        req = urllib.request.Request(self.url + path, data, headers or {})
        try:
            with self.opener.open(req, timeout=5) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def test_ingest_dashboard_and_actions(self):
        key = {"X-Api-Key": "k" * 20}
        body = json.dumps(rec(1)).encode()
        self.assertEqual(self.call("/api/telemetry", body, {"X-Api-Key": "wrong"})[0], 401)
        self.assertEqual(self.call("/api/telemetry", body, key)[0], 200)
        self.assertEqual(self.call("/api/telemetry", b"{", key)[0], 400)
        self.assertEqual(self.call("/")[0], 401)
        status, page = self.call("/", headers=self.auth)
        self.assertEqual(status, 200)
        self.assertIn(b"Machine monitor", page)
        status, fleet = self.call("/api/fleet", headers=self.auth)
        self.assertIn("press-01", [x["device"] for x in json.loads(fleet)["machines"]])

        cmd = json.dumps({"cmd": "cal_off"}).encode()
        # cross-site form posts lack the custom header
        self.assertEqual(self.call("/api/machines/press-01/command", cmd, self.auth)[0], 403)
        hdr = {**self.auth, "X-Requested-With": "dashboard", "Content-Type": "application/json"}
        self.assertEqual(self.call("/api/machines/press-01/command", cmd, hdr)[0], 200)
        self.assertEqual(self.call("/api/machines/ghost/command", cmd, hdr)[0], 404)
        self.assertEqual(self.call("/api/command?device=press-01")[0], 401)
        status, got = self.call("/api/command?device=press-01", headers=key)
        self.assertEqual(json.loads(got), {"cmd": "cal_off"})

        status, csv_text = self.call("/api/export.csv?kind=readings&days=1", headers=self.auth)
        self.assertEqual(status, 200)
        self.assertTrue(csv_text.startswith(b"time,device,ts,state"))
        self.assertEqual(self.call("/api/export.csv?kind=passwd", headers=self.auth)[0], 400)
        self.assertEqual(self.call("/api/events?days=abc", headers=self.auth)[0], 400)


if __name__ == "__main__":
    unittest.main()

def pick(fleet, device="press-01"):
    return next(x for x in fleet["machines"] if x["device"] == device)


class PhysicsTests(unittest.TestCase):
    """Signed uploads, attendance (setup / abandoned) and the physics fault matrix."""

    def test_signature_matches_the_firmware_test_vector(self):
        # Printed by firmware/test/test_core.cpp (testHmac) from the pure C++ HMAC-SHA256.
        body = b'{"device":"press-02","boot":7,"seq":42}'
        self.assertEqual(app.sign("0123456789abcdef", body),
                         "f2b70053d009f2498bf38bdc066a845b839d88c33b483cd044fcb1c1dacd9327")

    def test_new_fields_are_validated(self):
        r = app.validate(rec(1, flags=63, conf=250, idle_sub="IDLE_SETUP", cycle_count=3,
                             last_cycle_ms=12000, vib_low_hz=4, vib_mid_hz=90, vib_high_hz=17,
                             heap_free=180000, uptime_s=99, reset_reason="TASK_WDT"))
        self.assertEqual((r["flags"], r["conf"], r["idle_sub"]), (31, 100, "IDLE_SETUP"))
        for bad in ({"idle_sub": "NAPPING"}, {"flags": -1}, {"cycle_count": "many"},
                    {"reset_reason": 5}):
            with self.assertRaises(ValueError, msg=bad):
                app.validate(rec(1, **bad))

    def test_setup_idle_is_tagged_not_alerted(self):
        m, fake = make()
        start = at(10)
        feed(m, start, 40, setup_s=24, idle_sub="IDLE_SETUP")   # 20 min idle, operator knocking
        self.assertEqual(fake.sent, [])
        ev = m.events(1, now=start + 1300)
        self.assertEqual([e["reason"] for e in ev], ["Setup"])
        self.assertEqual(m.pareto(1, now=start + 1300)["press-01"][0]["reason"], "Setup")

    def test_abandoned_idle_alerts_before_the_normal_limit(self):
        m, fake = make()
        start = at(10)
        feed(m, start, 20, idle_sub="")                       # 10 min: below the 15 min limit
        self.assertEqual(fake.sent, [])
        feed(m, start + 600, 1, first_seq=21, abandoned_s=30, idle_sub="IDLE_ABANDONED")
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("unattended", fake.sent[0])
        feed(m, start + 630, 3, first_seq=22, abandoned_s=30, idle_sub="IDLE_ABANDONED")
        self.assertEqual(len(fake.sent), 1)                   # once per event

    def test_fault_flags_alert_once_with_their_own_cooldown(self):
        m, fake = make()
        t = at(10)
        m.ingest(rec(1, "ACTIVE", flags=1), now=t)
        m.ingest(rec(2, "ACTIVE", flags=1), now=t + 30)
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("stall", fake.sent[0])
        m.ingest(rec(3, "ACTIVE", flags=2), now=t + 60)       # a different flag is its own alert
        self.assertEqual(len(fake.sent), 2)
        self.assertIn("dry run", fake.sent[1])
        m.ingest(rec(4, "ACTIVE", flags=1), now=t + 1900)     # stall cool-down is 30 min
        self.assertEqual(len(fake.sent), 3)
        m.ingest(rec(5, "ACTIVE", flags=4), now=t + 1930)
        self.assertIn("wear", fake.sent[3])
        m.ingest(rec(6, "ACTIVE", flags=4), now=t + 1960)
        self.assertEqual(len(fake.sent), 4)
        flags = pick(m.fleet(now=t + 1970))["flags"]
        self.assertEqual(flags, ["TOOL_BEARING_WEAR"])

    def test_old_data_does_not_alert_on_flags(self):
        m, fake = make()
        m.ingest(rec(1, "ACTIVE", flags=7, age_s=3600), now=at(11))
        self.assertEqual(fake.sent, [])

    def test_fleet_and_digest_carry_the_new_fields(self):
        m, fake = make()
        t = at(10)
        for i in range(4):
            m.ingest(rec(1 + i, "ACTIVE", cycle_count=3, last_cycle_ms=12500, conf=88,
                         vib_low_hz=4, vib_mid_hz=90, vib_high_hz=150, heap_free=150000,
                         uptime_s=1000, reset_reason="POWERON", setup_s=0), now=t + 30 * (i + 1))
        f = pick(m.fleet(now=t + 125))
        self.assertEqual((f["cycles"], f["last_cycle_s"], f["conf"]), (12, 12.5, 88))
        self.assertEqual(f["bands"]["high"], 150)
        self.assertEqual(f["health"]["reset_reason"], "POWERON")
        self.assertIn("12 parts", m.digest_text(["press-01"], at(9), at(18)))
        self.assertIn("cycle_count", m.export_csv("readings", 1, now=t + 200).splitlines()[0])


class SignedHttpTests(unittest.TestCase):
    def serve(self, **env):
        self.monitor, _ = make(**env)
        server = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(self.monitor))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.url = f"http://127.0.0.1:{server.server_port}"
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def call(self, path, data=None, headers=None):
        req = urllib.request.Request(self.url + path, data, headers or {})
        try:
            with self.opener.open(req, timeout=5) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code

    def test_signed_and_legacy_requests(self):
        self.serve()
        body = json.dumps(rec(1)).encode()
        good = {"X-Signature": app.sign("k" * 20, body), "X-Device": "press-01"}
        self.assertEqual(self.call("/api/telemetry", body, good), 200)
        self.assertEqual(self.call("/api/telemetry", body + b" ", good), 401)   # tampered
        self.assertEqual(self.call("/api/telemetry", body, {"X-Signature": "0" * 64}), 401)
        self.assertEqual(self.call("/api/telemetry", body, {"X-Signature": app.sign("x" * 20, body)}), 401)
        self.assertEqual(self.call("/api/telemetry", json.dumps(rec(2)).encode(),
                                   {"X-Api-Key": "k" * 20}), 200)                # first firmware
        sig = app.sign("k" * 20, b"cmd:press-01")
        self.assertEqual(self.call("/api/command?device=press-01", None, {"X-Signature": sig}), 200)
        self.assertEqual(self.call("/api/command?device=other", None, {"X-Signature": sig}), 401)

    def test_signature_can_be_required(self):
        self.serve(REQUIRE_SIGNATURE="1")
        body = json.dumps(rec(1)).encode()
        self.assertEqual(self.call("/api/telemetry", body, {"X-Api-Key": "k" * 20}), 401)
        self.assertEqual(self.call("/api/telemetry", body,
                                   {"X-Signature": app.sign("k" * 20, body)}), 200)


class OpsTests(unittest.TestCase):
    """Escalation ladder, OEE, energy, peak demand and the webhook."""

    def test_escalation_ladder_and_reply_tagging(self):
        m, fake = make()
        start = at(10)
        feed(m, start, 2 * 5 + 2)                              # just over 5 min: the dashboard rung only
        self.assertEqual(fake.sent, [])
        self.assertEqual(pick(m.fleet(now=start + 340))["open_idle"]["alerted"], 1)
        feed(m, start + 330, 20, first_seq=13)                 # ... 15 min: supervisor
        self.assertEqual(fake.roles, ["supervisor"])
        self.assertRegex(fake.sent[0], r"\[#\d+\]$")
        feed(m, start + 930, 30, first_seq=33)                 # ... 30 min: manager, with the escalation wording
        self.assertEqual(fake.roles, ["supervisor", "manager"])
        self.assertIn("STILL", fake.sent[1])
        feed(m, start + 1830, 20, first_seq=63)
        self.assertEqual(len(fake.sent), 2)                    # the ladder ends there
        # a reply that names a reason tags the downtime, which silences nothing further
        answer = m.bot.handle("tool change", reply_to_text=fake.sent[0], now=start + 2000)
        self.assertIn("Tool Change", answer)
        self.assertEqual(m.events(1, now=start + 2000)[0]["reason"], "Tool Change")

    def test_tagged_stop_never_escalates(self):
        m, fake = make()
        start = at(10)
        feed(m, start, 6)
        eid = m.events(1, now=start + 200)[0]["id"]
        m.tag(eid, "No Material")
        feed(m, start + 180, 80, first_seq=7)
        self.assertEqual(fake.sent, [])

    def test_unattended_goes_straight_to_the_supervisor(self):
        m, fake = make()
        start = at(10)
        feed(m, start, 3)
        feed(m, start + 90, 1, first_seq=4, abandoned_s=30, idle_sub="IDLE_ABANDONED")
        self.assertEqual(fake.roles, ["supervisor"])

    def test_oee_energy_and_idle_cost_for_a_machine(self):
        m, _ = make()
        start = at(10)
        for i in range(120):       # 1 h of 30 s readings: 40 min working (60 parts), 20 min idle
            working = i < 80
            m.ingest(rec(1 + i, "ACTIVE" if working else "IDLE", active_s=30 if working else 0,
                         idle_s=0 if working else 30, off_s=0, idle_wh=0 if working else 10.0,
                         active_wh=60.0 if working else 0, cycle_count=1 if working and i % 4 == 0 else 0),
                     now=start + 30 * (i + 1))
        o = m.oee_machine("press-01", start + 3601)
        self.assertEqual(o["parts"], 20)
        self.assertAlmostEqual(o["run_s"], 2400)
        self.assertAlmostEqual(o["oee"]["availability"], 2 / 3, places=3)
        self.assertIsNone(o["oee"]["performance"])               # no target cycle time configured
        self.assertEqual(o["stops"]["Major"]["count"], 1)        # the 20 idle minutes
        self.assertAlmostEqual(o["energy"]["kwh_active"], 80 * 0.06)
        self.assertAlmostEqual(o["energy"]["kwh_idle"], 40 * 0.01)
        self.assertAlmostEqual(o["energy"]["cost_idle"], 0.4 * 9)           # TARIFF_PER_KWH default 9
        self.assertAlmostEqual(o["idle_cost"], 1200 / 3 )                   # 20 min at 1200/h
        self.assertAlmostEqual(o["avg_cycle_s"], 2400 / 20)

    def test_performance_against_a_target_cycle_time(self):
        factory = {**FACTORY, "machines": {**FACTORY["machines"], "press-01": {
            "name": "Press 1", "cost_per_hour": 1200, "target_cycle_s": 100, "tariff_per_kwh": 12}}}
        cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20, "DASHBOARD_PASSWORD": "password1"},
                         factory=factory)
        m = app.Monitor(cfg, Fake())
        OPEN.append(m)
        start = at(10)
        for i in range(40):        # 20 min working, 10 parts at a 100 s target: P = 1000/1200
            m.ingest(rec(1 + i, "ACTIVE", active_s=30, idle_s=0, idle_wh=0, active_wh=30.0,
                         cycle_count=1 if i % 4 == 0 else 0), now=start + 30 * (i + 1))
        o = m.oee_machine("press-01", start + 1201)
        self.assertAlmostEqual(o["oee"]["performance"], 1000 / 1200, places=3)
        self.assertAlmostEqual(o["oee"]["oee"], 1.0 * 1000 / 1200, places=3)
        self.assertAlmostEqual(o["energy"]["cost_active"], 40 * 0.03 * 12)  # machine tariff
        self.assertAlmostEqual(m.oee_all(start + 1201)["plant_oee"], 1000 / 1200, places=3)

    def test_peak_demand_machine_and_plant(self):
        factory = {**FACTORY, "machines": {**FACTORY["machines"], "press-01": {
            "name": "Press 1", "cost_per_hour": 1200, "peak_kw": 5}}}
        cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20, "DASHBOARD_PASSWORD": "password1",
                          "PEAK_DEMAND_KW": "6"}, factory=factory)
        fake = Fake()
        m = app.Monitor(cfg, fake)
        OPEN.append(m)
        t = at(10)
        m.ingest(rec(1, "ACTIVE", active_s=30, idle_s=0, idle_wh=0, active_wh=40.0), now=t + 30)   # 4.8 kW
        self.assertEqual(fake.sent, [])
        m.ingest(rec(2, "ACTIVE", active_s=30, idle_s=0, idle_wh=0, active_wh=70.0), now=t + 60)   # 8.4 kW
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("8.4 kW", fake.sent[0])
        m.ingest(rec(3, "ACTIVE", active_s=30, idle_s=0, idle_wh=0, active_wh=70.0), now=t + 90)
        self.assertEqual(len(fake.sent), 1)                       # 30 minute cool-down
        self.assertTrue(m.check_peak_demand(now=t + 100))          # the plant total is also above 6 kW
        self.assertEqual(fake.roles[-1], "supervisor")
        self.assertFalse(m.check_peak_demand(now=t + 110))

    def test_webhook_gets_signed_state_and_fault_events(self):
        import hashlib
        import hmac as hm
        import time
        got = []

        class Sink(BaseHTTPRequestHandler):
            def do_POST(self):
                body = self.rfile.read(int(self.headers["Content-Length"]))
                got.append((body, self.headers.get("X-Signature")))
                self.send_response(200)
                self.end_headers()

            def log_message(self, *a):
                pass

        sink = ThreadingHTTPServer(("127.0.0.1", 0), Sink)
        threading.Thread(target=sink.serve_forever, daemon=True).start()
        self.addCleanup(sink.server_close)
        self.addCleanup(sink.shutdown)
        m, _ = make(WEBHOOK_URL=f"http://127.0.0.1:{sink.server_port}/hook", WEBHOOK_SECRET="s3cret")
        t = at(10)
        m.ingest(rec(1, "IDLE"), now=t + 30)                        # first sighting: nothing to compare
        m.ingest(rec(2, "ACTIVE", active_s=30, idle_s=0), now=t + 60)
        m.ingest(rec(3, "ACTIVE", active_s=30, idle_s=0, flags=1), now=t + 90)
        m.ingest(rec(4, "ACTIVE", active_s=30, idle_s=0, flags=0), now=t + 120)
        for _ in range(100):
            if len(got) >= 3:
                break
            time.sleep(0.05)
        events = [json.loads(b) for b, _ in got]
        self.assertEqual([(e["type"], e.get("to") or e.get("fault"), e.get("active")) for e in events],
                         [("state_change", "ACTIVE", None), ("fault", "MOTOR_STALL_JAM", True),
                          ("fault", "MOTOR_STALL_JAM", False)])
        for body, sig in got:
            self.assertEqual(sig, "sha256=" + hm.new(b"s3cret", body, hashlib.sha256).hexdigest())

    def test_no_webhook_events_for_backfilled_history(self):
        m, _ = make(WEBHOOK_URL="http://127.0.0.1:9/never")
        m.webhook.q.queue.clear()
        t = at(10)
        m.ingest(rec(1, "IDLE", age_s=7200), now=t)
        m.ingest(rec(2, "ACTIVE", active_s=30, idle_s=0, age_s=7100), now=t)
        self.assertTrue(m.webhook.q.empty())


class ChatTests(unittest.TestCase):
    def setUp(self):
        self.m, self.fake = make()
        self.t = at(10)
        for i in range(20):
            self.m.ingest(rec(1 + i, "ACTIVE", active_s=30, idle_s=0, idle_wh=0, active_wh=20.0,
                              cycle_count=1 if i % 5 == 0 else 0), now=self.t + 30 * (i + 1))
        self.now = self.t + 650

    def test_status_today_cost(self):
        bot = self.m.bot
        self.assertIn("Press 1: ACTIVE", bot.handle("/status", now=self.now))
        today = bot.handle("/today", now=self.now)
        self.assertIn("Press 1: OEE", today)
        self.assertIn("4 parts", today)
        cost = bot.handle("/cost", now=self.now)
        self.assertIn("Idle cost today", cost)
        self.assertIn("kWh", cost)
        self.assertIn("/status", bot.handle("/help"))
        self.assertIn("did not understand", bot.handle("blah"))

    def test_tag_commands(self):
        feed(self.m, self.t + 600, 3, first_seq=40)
        eid = self.m.events(1, now=self.t + 800)[0]["id"]
        bot = self.m.bot
        self.assertIn("Which reason", bot.handle(f"/tag {eid} banana"))
        self.assertIn("No downtime", bot.handle("/tag 9999 setup"))
        self.assertIn("Tagged", bot.handle(f"#{eid} no operator"))
        self.assertEqual(self.m.events(1, now=self.t + 800)[0]["reason"], "No Operator")
        self.assertIn("Use: /tag", bot.handle("/tag"))

    def test_reason_matching(self):
        import chat
        r = app.REASONS
        self.assertEqual(chat.match_reason("tool change", r), "Tool Change")
        self.assertEqual(chat.match_reason("TOOLCHANGE", r), "Tool Change")
        self.assertEqual(chat.match_reason("no mat", r), "No Material")
        self.assertIsNone(chat.match_reason("no", r))          # ambiguous or too short
        self.assertIsNone(chat.match_reason("lunch", r))

    def test_telegram_updates_only_from_allowed_chats(self):
        import chat
        ups = [{"update_id": 1, "message": {"chat": {"id": 42}, "text": "/status", "message_id": 7}},
               {"update_id": 2, "message": {"chat": {"id": 666}, "text": "/status", "message_id": 8}},
               {"update_id": 3, "message": {"chat": {"id": 42}, "text": "x",
                                            "reply_to_message": {"text": "alert [#5]"}, "message_id": 9}},
               {"update_id": 4, "edited_message": {"chat": {"id": 42}, "text": "no"}}]
        out = list(chat.telegram_updates(ups, {"42"}))
        self.assertEqual([(c, t, r) for c, t, r, _ in out], [("42", "/status", None), ("42", "x", "alert [#5]")])

    def test_telegram_poller_round_trip(self):
        import chat

        class Opener:
            calls = []

            def open(self, req, timeout=0):
                Opener.calls.append((req.full_url.rsplit("/", 1)[1], json.loads(req.data)))

                class R:
                    def __enter__(s):
                        return s

                    def __exit__(s, *a):
                        pass

                    def read(s):
                        return json.dumps({"result": [
                            {"update_id": 10, "message": {"chat": {"id": 42}, "text": "/status", "message_id": 3}}]}).encode()
                return R()

        poller = chat.TelegramPoller(self.m.bot, {"TELEGRAM_BOT_TOKEN": "t", "TELEGRAM_CHAT_ID": "42"}, Opener())
        self.assertEqual(poller.poll_once(), 1)
        self.assertEqual(poller.offset, 11)
        methods = [c[0] for c in Opener.calls]
        self.assertEqual(methods, ["getUpdates", "sendMessage"])
        self.assertEqual(Opener.calls[1][1]["chat_id"], "42")

    def test_whatsapp_signature_and_messages(self):
        import chat
        import hashlib
        import hmac as hm
        body = json.dumps({"entry": [{"changes": [{"value": {"messages": [
            {"from": "919800000001", "text": {"body": "/status"}},
            {"from": "911111111111", "text": {"body": "/status"}}]}}]}]}).encode()
        good = "sha256=" + hm.new(b"appsecret", body, hashlib.sha256).hexdigest()
        self.assertTrue(chat.whatsapp_signature_ok("appsecret", body, good))
        self.assertFalse(chat.whatsapp_signature_ok("appsecret", body + b" ", good))
        self.assertFalse(chat.whatsapp_signature_ok("", body, good))
        self.assertFalse(chat.whatsapp_signature_ok("appsecret", body, "sha256=00"))
        msgs = list(chat.whatsapp_messages(json.loads(body), ["+91 98000 00001"]))
        self.assertEqual(msgs, [("919800000001", "/status")])


class OpsHttpTests(unittest.TestCase):
    def serve(self, **env):
        self.monitor, self.fake = make(**env)
        t = at(10)
        for i in range(10):
            self.monitor.ingest(rec(1 + i, "IDLE"), now=t + 30 * (i + 1))
        server = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(self.monitor))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.url = f"http://127.0.0.1:{server.server_port}"
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.auth = {"Authorization": "Basic " + base64.b64encode(b"a:password1").decode()}

    def call(self, path, data=None, headers=None):
        req = urllib.request.Request(self.url + path, data, headers or {})
        try:
            with self.opener.open(req, timeout=5) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def test_tv_wallboard_with_token_or_login(self):
        self.serve(TV_TOKEN="tvtoken123")
        self.assertEqual(self.call("/tv")[0], 401)
        self.assertEqual(self.call("/tv?token=wrong")[0], 401)
        self.assertEqual(self.call("/tv?token=tvtoken123")[0], 200)
        self.assertEqual(self.call("/tv", headers=self.auth)[0], 200)
        status, body = self.call("/api/tv?token=tvtoken123")
        data = json.loads(body)
        self.assertEqual(status, 200)
        self.assertIn("press-01", [x["device"] for x in data["machines"]])
        self.assertIn("plant_oee", data)
        self.assertEqual(self.call("/api/fleet?token=tvtoken123")[0], 401)   # the token opens only the board

    def test_operator_page_and_tagging_by_link(self):
        self.serve()
        token = self.monitor.mobile_token("press-01")
        self.assertEqual(self.call("/m/press-01?t=" + token)[0], 200)
        self.assertEqual(self.call("/m/press-01?t=nope")[0], 403)
        self.assertEqual(self.call("/m/press-01")[0], 403)
        self.assertEqual(self.call("/api/m/press-01?t=" + self.monitor.mobile_token("other"))[0], 403)
        view = json.loads(self.call("/api/m/press-01?t=" + token)[1])
        self.assertEqual(view["name"], "Press 1")
        self.assertIsNotNone(view["event"])
        post = lambda body: self.call("/api/m/press-01/tag", json.dumps(body).encode(),
                                      {"Content-Type": "application/json"})
        self.assertEqual(post({"t": "bad", "reason": "Setup"})[0], 403)
        self.assertEqual(post({"t": token, "reason": "Napping"})[0], 400)
        self.assertEqual(post({"t": token, "reason": "Maintenance"})[0], 200)
        self.assertEqual(self.monitor.events(1, now=at(10, 30))[0]["reason"], "Maintenance")

    def test_labels_qr_and_backup(self):
        self.serve(BASE_URL="http://plant.local:8000")
        self.assertEqual(self.call("/labels")[0], 401)
        status, page = self.call("/labels", headers=self.auth)
        self.assertEqual(status, 200)
        self.assertIn(b"/qr/press-01.svg", page)
        status, svg = self.call("/qr/press-01.svg", headers=self.auth)
        self.assertEqual((status, svg[:4]), (200, b"<svg"))
        status, blob = self.call("/api/backup.db")
        self.assertEqual(status, 401)
        status, blob = self.call("/api/backup.db", headers=self.auth)
        self.assertEqual(status, 200)
        self.assertTrue(blob.startswith(b"SQLite format 3"))
        import os
        import sqlite3
        import tempfile
        with tempfile.NamedTemporaryFile(suffix=".db", delete=False) as fh:
            fh.write(blob)
        try:
            con = sqlite3.connect(fh.name)
            self.assertEqual(con.execute("SELECT COUNT(*) FROM readings").fetchone()[0], 10)
            con.close()
        finally:
            os.unlink(fh.name)

    def test_oee_endpoint(self):
        self.serve()
        self.assertEqual(self.call("/api/oee")[0], 401)
        data = json.loads(self.call("/api/oee", headers=self.auth)[1])
        self.assertEqual(data["machines"][0]["device"], "press-01")
        self.assertIn("kwh_total", data["energy"])

    def test_whatsapp_webhook_verification_and_inbound(self):
        import hashlib
        import hmac as hm
        self.serve(WA_VERIFY_TOKEN="verify1", WA_APP_SECRET="appsecret", WA_TO="919800000001")
        self.assertEqual(self.call("/api/whatsapp?hub.mode=subscribe&hub.verify_token=verify1&hub.challenge=777"),
                         (200, b"777"))
        self.assertEqual(self.call("/api/whatsapp?hub.mode=subscribe&hub.verify_token=x&hub.challenge=777")[0], 403)
        eid = self.monitor.events(1, now=at(10, 30))[0]["id"]
        body = json.dumps({"entry": [{"changes": [{"value": {"messages": [
            {"from": "919800000001", "text": {"body": f"#{eid} setup"}}]}}]}]}).encode()
        sig = "sha256=" + hm.new(b"appsecret", body, hashlib.sha256).hexdigest()
        self.assertEqual(self.call("/api/whatsapp", body, {"X-Hub-Signature-256": "sha256=00"})[0], 403)
        self.assertEqual(self.call("/api/whatsapp", body, {"X-Hub-Signature-256": sig})[0], 200)
        self.assertEqual(self.monitor.events(1, now=at(10, 30))[0]["reason"], "Setup")


class StartTests(unittest.TestCase):
    def test_each_motor_start_is_recorded_once(self):
        m, _ = make()
        t = at(10)
        m.ingest(rec(1, "IDLE", inrush_peak_a=22.5, ramp_ms=2100, starts=3), now=t + 30)
        m.ingest(rec(2, "IDLE", inrush_peak_a=22.5, ramp_ms=2100, starts=3), now=t + 60)   # same start again
        m.ingest(rec(3, "ACTIVE", active_s=30, idle_s=0, inrush_peak_a=31.0, ramp_ms=15000, starts=4,
                     ramp_timeout=True), now=t + 90)
        rows = m.starts(1, now=t + 100)
        self.assertEqual([(r["n"], r["peak_a"], r["ramp_ms"], r["timed_out"]) for r in rows],
                         [(4, 31.0, 15000, 1), (3, 22.5, 2100, 0)])
        last = pick(m.fleet(now=t + 100))["last_start"]
        self.assertEqual((last["peak_a"], last["timed_out"]), (31.0, True))
        m.ingest(rec(4, "IDLE"), now=t + 120)                    # a record without start data adds nothing
        self.assertEqual(len(m.starts(1, now=t + 130)), 2)
        with self.assertRaises(ValueError):
            app.validate(rec(5, ramp_ms="slow"))
