"""Run from the server folder:  python3 -m unittest -v"""
import base64
import json
import threading
import unittest
import urllib.error
import urllib.request
from datetime import datetime
from http.server import ThreadingHTTPServer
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

    def send(self, text):
        self.sent.append(text)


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
