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


class Fake:
    def __init__(self):
        self.sent = []

    def send(self, text):
        self.sent.append(text)


def at(hour, minute=0, day=15):  # 15 Dec 2026 is a Tuesday
    return datetime(2026, 12, day, hour, minute, tzinfo=ZoneInfo("Asia/Kolkata")).timestamp()


def rec(seq, state="IDLE", **over):
    r = {"device": "press-01", "boot": 1, "seq": seq, "age_s": 0, "off_s": 0,
         "idle_s": 0, "active_s": 0, "fault_s": 0, "idle_wh": 0, "active_wh": 0,
         "amps": 6.0, "vib_mg": 40, "peak_hz": 25, "state": state, "anomaly": False}
    r[{"IDLE": "idle_s", "ACTIVE": "active_s", "OFF": "off_s", "FAULT": "fault_s"}[state]] = 30
    r["idle_wh"] = 9.0 if state == "IDLE" else 0
    r.update(over)
    return r


def make(**env):
    cfg = app.Config({"DB_PATH": ":memory:", "API_KEY": "k" * 20,
                      "DASHBOARD_PASSWORD": "password1", **env})
    fake = Fake()
    return app.Monitor(cfg, fake), fake


def feed(monitor, start, count, first_seq=1, state="IDLE", **over):
    for i in range(count):
        monitor.ingest(rec(first_seq + i, state, **over), now=start + 30 * (i + 1))


class RuleTests(unittest.TestCase):
    def test_idle_alert_fires_once_after_15_minutes(self):
        m, fake = make()
        feed(m, at(10), 29)
        self.assertEqual(fake.sent, [])
        feed(m, at(10) + 29 * 30, 20, first_seq=30)
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("idle for 15 min", fake.sent[0])

    def test_work_resets_the_idle_clock(self):
        m, fake = make()
        feed(m, at(10), 20)
        feed(m, at(10, 10), 1, first_seq=21, state="ACTIVE")
        feed(m, at(10, 10) + 30, 20, first_seq=22)
        self.assertEqual(fake.sent, [])

    def test_no_alert_outside_shift_or_on_sunday(self):
        m, fake = make()
        feed(m, at(20), 60)
        feed(m, at(10, day=20), 60, first_seq=100)
        self.assertEqual(fake.sent, [])

    def test_only_time_inside_the_shift_counts(self):
        m, fake = make()
        feed(m, at(8, 40), 60)  # 08:40 to 09:10
        self.assertEqual(fake.sent, [])

    def test_duplicates_are_ignored(self):
        m, fake = make()
        for _ in range(60):
            m.ingest(rec(1), now=at(10))
        self.assertEqual(fake.sent, [])
        self.assertAlmostEqual(m.summary(now=at(10))[0]["idle_kwh"], 0.009)

    def test_backfilled_data_is_stored_but_does_not_alert(self):
        m, fake = make()
        for i in range(40):
            m.ingest(rec(i + 1, age_s=3600 - 30 * i), now=at(12))
        self.assertEqual(fake.sent, [])
        self.assertAlmostEqual(m.summary(now=at(12))[0]["idle_h"], 40 * 30 / 3600)

    def test_offline_alert_once(self):
        m, fake = make()
        feed(m, at(10), 1)
        m.check_offline(now=at(10, 10))
        m.check_offline(now=at(10, 11))
        self.assertEqual(len(fake.sent), 1)

    def test_fault_is_reported_and_not_counted_as_idle(self):
        m, fake = make()
        feed(m, at(10), 40, state="FAULT")
        self.assertEqual(len(fake.sent), 1)
        self.assertIn("sensor fault", fake.sent[0])

    def test_overnight_shift(self):
        cfg = app.Config({"SHIFT_START": "22:00", "SHIFT_END": "06:00", "SHIFT_DAYS": "tue"})
        self.assertIsNotNone(cfg.shift_start_of(at(2, day=16)))  # Tue night
        self.assertIsNone(cfg.shift_start_of(at(2, day=15)))     # Mon night

    def test_bad_input_rejected(self):
        for bad in (rec(1, device="<script>"), rec(1, amps=float("nan")),
                    rec(1, idle_s=-5), {**rec(1), "seq": "x"}, []):
            with self.assertRaises(ValueError):
                app.validate(bad)


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.monitor, _ = make()
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(self.monitor))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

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

    def test_ingest_and_dashboard(self):
        body = json.dumps(rec(1)).encode()
        self.assertEqual(self.call("/api/telemetry", body, {"X-Api-Key": "wrong"})[0], 401)
        self.assertEqual(self.call("/api/telemetry", body, {"X-Api-Key": "k" * 20})[0], 200)
        self.assertEqual(self.call("/api/telemetry", b"{", {"X-Api-Key": "k" * 20})[0], 400)
        self.assertEqual(self.call("/")[0], 401)
        auth = {"Authorization": "Basic " + base64.b64encode(b"a:password1").decode()}
        status, page = self.call("/", headers=auth)
        self.assertEqual(status, 200)
        self.assertIn(b"press-01", page)


if __name__ == "__main__":
    unittest.main()
