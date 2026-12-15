#!/usr/bin/env python3
"""Telemetry server, fleet dashboard and alerts for the clip-on machine monitor.

Python 3.9+ standard library only (CLAUDE.md). Run:  python3 app.py
Settings: environment variables or server/.env. Machines, shifts, breaks and
hourly costs: server/factory.json (see factory.example.json).
"""
import base64
import csv
import hashlib
import hmac
import html
import io
import json
import math
import os
import re
import sqlite3
import statistics
import sys
import tempfile
import threading
import time
import urllib.parse
import urllib.request
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from zoneinfo import ZoneInfo

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import chat  # noqa: E402
import hooks  # noqa: E402
import mdns  # noqa: E402
import oee  # noqa: E402
import profiles  # noqa: E402
import qr  # noqa: E402
DAY_NAMES = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]
DEVICE_RE = re.compile(r"[A-Za-z0-9_-]{1,32}")
# Keep in step with firmware/monitor/monitor_core.h and sim/virtual_factory.py.
# OFFLINE is never sent: the server decides it from missing heartbeats.
STATES = ("OFF", "IDLE", "ACTIVE", "FAULT", "DETACHED")
REQUIRED = ("off_s", "idle_s", "active_s", "fault_s", "idle_wh", "active_wh",
            "amps", "vib_mg", "peak_hz", "age_s", "boot", "seq")
OPTIONAL = ("detached_s", "active_amps", "active_mg", "queued",
            "setup_s", "abandoned_s", "conf", "flags", "cycle_count", "last_cycle_ms",
            "vib_low_hz", "vib_mid_hz", "vib_high_hz", "heap_free", "uptime_s",
            "arc_s", "heater_wh", "vel_rms_mm_s",
            "inrush_peak_a", "ramp_ms", "starts")
# Keep in step with firmware/monitor/monitor_core.h FaultFlag and sim/virtual_factory.py.
FLAG_NAMES = {1: "MOTOR_STALL_JAM", 2: "GHOST_ACTIVE_DRY_RUN", 4: "TOOL_BEARING_WEAR",
              8: "DRY_RUN_CAVITATION", 16: "DOUBLE_HIT"}
IDLE_SUBS = ("", "IDLE_SETUP", "IDLE_ABANDONED")
FLAG_TEXT = {
    1: "motor stall / jam: current is far above normal and nothing is vibrating. Switch it off "
       "and check for a jam before the motor burns out.",
    2: "dry run: it draws working current but is not cutting (no cutting vibration). Check the "
       "tool, the workpiece and the feed.",
    4: "tool / bearing wear: current and high-frequency vibration have both been creeping up "
       "above this machine's own baseline. Plan a tool change or bearing check.",
}
FLAG_TEXT[8] = ("dry run / cavitation: current has dropped more than 25% while high-frequency "
                "vibration rose more than 40%. The pump is starved: check the suction side, the tank "
                "level and the strainer, and stop it before the seal burns.")
FLAG_TEXT[16] = ("double hit: a second impact inside one stroke. Check the clutch and brake before "
                 "the next shift; a press that double-strokes is a safety risk.")
FLAG_REPEAT_S = {1: 1800, 2: 2 * 3600, 4: 12 * 3600, 8: 1800, 16: 1800}
REASONS = ("Tool Change", "Maintenance", "No Material", "Setup", "No Operator", "Other")
COMMANDS = ("cal_off", "cal_idle", "cal_active", "cal_abort", "cal_clear")


def load_dotenv(path=os.path.join(HERE, ".env")):
    if not os.path.exists(path):
        return
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                key, value = line.split("=", 1)
                os.environ.setdefault(key.strip(), value.strip().strip('"'))


def minutes(text):
    h, m = text.strip().split(":")
    h, m = int(h), int(m)
    if not (0 <= h <= 24 and 0 <= m < 60):
        raise ValueError("bad time " + text)
    return h * 60 + m


# ---------- shifts ----------

class Shift:
    def __init__(self, name, start, end, days, breaks=()):
        self.name = name
        self.start = minutes(start)
        self.length = (minutes(end) - self.start) % 1440 or 1440
        self.days = {d.strip().lower()[:3] for d in days}
        self.breaks = [(minutes(a), (minutes(b) - minutes(a)) % 1440) for a, b in breaks]

    def window(self, ts, tz):
        """(start_ts, end_ts) of this shift's run containing ts, or None."""
        local = datetime.fromtimestamp(ts, tz)
        for back in (0, 1):  # an overnight shift may have started yesterday
            day = (local - timedelta(days=back)).date()
            if DAY_NAMES[day.weekday()] not in self.days:
                continue
            start = datetime(day.year, day.month, day.day, tzinfo=tz) + timedelta(minutes=self.start)
            end = start + timedelta(minutes=self.length)
            if start.timestamp() <= ts < end.timestamp():
                return start.timestamp(), end.timestamp()
        return None

    def on_break(self, ts, tz):
        local = datetime.fromtimestamp(ts, tz)
        minute = local.hour * 60 + local.minute + local.second / 60
        return any((minute - b) % 1440 < length for b, length in self.breaks)


class Machine:
    def __init__(self, device, name, cost_per_hour, shifts, tariff=None, peak_kw=0.0, target_cycle_s=0.0,
                 profile=""):
        self.device, self.name, self.cost_per_hour, self.shifts = device, name, cost_per_hour, shifts
        self.profile = profile
        self.tariff, self.peak_kw, self.target_cycle_s = tariff, peak_kw, target_cycle_s

    def shift_at(self, ts, tz):
        """(shift, start_ts, end_ts) if ts is inside a shift (breaks included)."""
        for s in self.shifts:
            w = s.window(ts, tz)
            if w:
                return s, w[0], w[1]
        return None

    def paid(self, ts, tz):
        hit = self.shift_at(ts, tz)
        return bool(hit) and not hit[0].on_break(ts, tz)


class Config:
    def __init__(self, env=os.environ, factory=None):
        self.api_key = env.get("API_KEY", "")
        self.password = env.get("DASHBOARD_PASSWORD", "")
        self.db_path = env.get("DB_PATH", os.path.join(HERE, "monitor.db"))
        self.host = env.get("HOST", "0.0.0.0")
        self.port = int(env.get("PORT", "8000"))
        self.idle_alert_s = float(env.get("IDLE_ALERT_MINUTES", "15")) * 60
        self.heartbeat_s = float(env.get("HEARTBEAT_SECONDS", "120"))
        self.offline_s = float(env.get("OFFLINE_ALERT_MINUTES", "5")) * 60
        self.tariff = float(env.get("TARIFF_PER_KWH", "9"))
        self.currency = env.get("CURRENCY", "₹")
        self.wear_ratio = float(env.get("WEAR_DRIFT_PERCENT", "25")) / 100
        self.require_signature = env.get("REQUIRE_SIGNATURE", "0") in ("1", "true", "yes")
        self.plant_peak_kw = float(env.get("PEAK_DEMAND_KW", "0"))
        self.webhook_url = env.get("WEBHOOK_URL", "")
        self.webhook_secret = env.get("WEBHOOK_SECRET", "")
        self.base_url = env.get("BASE_URL", "").rstrip("/")
        self.tv_token = env.get("TV_TOKEN", "")
        self.env = env
        if factory is None:
            path = env.get("FACTORY_FILE", os.path.join(HERE, "factory.json"))
            factory = json.load(open(path, encoding="utf-8")) if os.path.exists(path) else {}
        self.tz = ZoneInfo(factory.get("timezone", env.get("TIMEZONE", "Asia/Kolkata")))
        default_shift = {"name": "Day", "start": env.get("SHIFT_START", "09:00"),
                         "end": env.get("SHIFT_END", "18:00"),
                         "days": env.get("SHIFT_DAYS", "mon,tue,wed,thu,fri,sat").split(","),
                         "breaks": []}
        d = factory.get("default", {})
        self.default = {"cost_per_hour": float(d.get("cost_per_hour", env.get("COST_PER_HOUR", "500"))),
                        "shifts": d.get("shifts", [default_shift])}
        for k in ("tariff_per_kwh", "peak_kw", "target_cycle_s"):
            if k in d:
                self.default[k] = float(d[k])
        idle_min = self.idle_alert_s / 60
        self.ladder = list(factory.get("escalation") or (
            {"after_min": min(5, idle_min), "role": "dashboard"},
            {"after_min": idle_min, "role": "supervisor"},
            {"after_min": max(30, 2 * idle_min), "role": "manager"}))
        for rung in self.ladder:
            if rung.get("role") not in ("dashboard", "supervisor", "manager") or not rung.get("after_min", 0) > 0:
                raise ValueError("bad escalation rung in factory.json: " + str(rung))
        self.ladder.sort(key=lambda r: r["after_min"])
        self.machines = {}
        for dev, m in factory.get("machines", {}).items():
            if not DEVICE_RE.fullmatch(dev):
                raise ValueError("bad machine id in factory.json: " + dev)
            self.machines[dev] = self._machine(dev, m)

    def _machine(self, dev, m):
        shifts = [Shift(s.get("name", "Shift"), s["start"], s["end"], s.get("days", DAY_NAMES),
                        s.get("breaks", ())) for s in m.get("shifts", self.default["shifts"])]
        return Machine(dev, m.get("name", dev),
                       float(m.get("cost_per_hour", self.default["cost_per_hour"])), shifts,
                       float(m.get("tariff_per_kwh", self.default.get("tariff_per_kwh", self.tariff))),
                       float(m.get("peak_kw", self.default.get("peak_kw", 0))),
                       float(m.get("target_cycle_s", self.default.get("target_cycle_s", 0))),
                       self._profile_id(dev, m.get("profile", "")))

    @staticmethod
    def _profile_id(dev, pid):
        if pid and pid not in profiles.PROFILES:
            raise ValueError(f"factory.json: {dev} has unknown profile {pid}")
        return pid

    def machine(self, dev):
        if dev not in self.machines:
            self.machines[dev] = self._machine(dev, {})
        return self.machines[dev]


# ---------- alerts ----------

class Notifier:
    """Sends to every channel that is configured; always logs."""

    def __init__(self, env):
        self.env = env

    def send(self, text, role="default"):
        print("ALERT:", text, flush=True)
        threading.Thread(target=self._deliver, args=(text, role), daemon=True).start()

    def _post(self, url, payload, headers=None):
        req = urllib.request.Request(
            url, json.dumps(payload).encode(),
            {"Content-Type": "application/json", **(headers or {})})
        with urllib.request.urlopen(req, timeout=15) as res:
            res.read()

    def _target(self, name, role):
        """Chat ids / numbers for a role; supervisor and manager fall back to the default."""
        e = self.env
        if role == "default":
            return e.get(name, "")
        specific = {"TELEGRAM_CHAT_ID": f"TELEGRAM_{role.upper()}_CHAT_ID",
                    "WA_TO": f"WA_TO_{role.upper()}"}[name]
        return e.get(specific) or e.get(name, "")

    def _deliver(self, text, role="default"):
        e = self.env
        chat_id = self._target("TELEGRAM_CHAT_ID", role)
        if e.get("TELEGRAM_BOT_TOKEN") and chat_id:
            try:
                self._post(
                    f"https://api.telegram.org/bot{e['TELEGRAM_BOT_TOKEN']}/sendMessage",
                    {"chat_id": chat_id, "text": text})
            except Exception as ex:  # never print the URL: it holds the token
                print("Telegram send failed:", type(ex).__name__, flush=True)
        if e.get("WA_ACCESS_TOKEN") and e.get("WA_PHONE_NUMBER_ID"):
            version = e.get("WA_API_VERSION", "v26.0")
            url = f"https://graph.facebook.com/{version}/{e['WA_PHONE_NUMBER_ID']}/messages"
            for number in filter(None, self._target("WA_TO", role).split(",")):
                # Alerts you start yourself must use an approved template.
                body = {
                    "messaging_product": "whatsapp",
                    "to": number.strip(),
                    "type": "template",
                    "template": {
                        "name": e.get("WA_TEMPLATE", "machine_alert"),
                        "language": {"code": e.get("WA_TEMPLATE_LANG", "en")},
                        "components": [{"type": "body", "parameters": [
                            {"type": "text", "text": text[:1000]}]}],
                    },
                }
                try:
                    self._post(url, body,
                               {"Authorization": f"Bearer {e['WA_ACCESS_TOKEN']}"})
                except Exception as ex:
                    print("WhatsApp send failed:", type(ex).__name__, flush=True)


# ---------- input ----------

def validate(data):
    """Return a clean record or raise ValueError."""
    if not isinstance(data, dict):
        raise ValueError("not an object")
    device = data.get("device")
    if not isinstance(device, str) or not DEVICE_RE.fullmatch(device):
        raise ValueError("bad device id")
    rec = {"device": device}

    def num(key, required):
        v = data.get(key, None if required else 0)
        if isinstance(v, bool) or not isinstance(v, (int, float)) \
                or not math.isfinite(v) or v < 0 or v > 1e10:
            raise ValueError("bad " + key)
        return v

    for key in REQUIRED:
        rec[key] = num(key, True)
    for key in OPTIONAL:
        rec[key] = num(key, False)
    rssi = data.get("rssi", 0)
    if isinstance(rssi, bool) or not isinstance(rssi, (int, float)) or not -130 <= rssi <= 0:
        raise ValueError("bad rssi")
    rec["rssi"] = int(rssi)
    rec["flags"] = int(rec["flags"]) & 31
    rec["conf"] = min(100, rec["conf"])
    if data.get("state") not in STATES:
        raise ValueError("bad state")
    rec["state"] = data["state"]
    rec["anomaly"] = 1 if data.get("anomaly") is True else 0
    rec["ramp_timeout"] = 1 if data.get("ramp_timeout") is True else 0
    sub = data.get("idle_sub", "")
    if sub not in IDLE_SUBS:
        raise ValueError("bad idle_sub")
    rec["idle_sub"] = sub
    prof = data.get("profile", "")
    if prof != "" and prof not in profiles.PROFILES:
        raise ValueError("bad profile")
    rec["profile"] = prof
    zone = data.get("iso_zone", "")
    if zone not in ("", "A", "B", "C", "D"):
        raise ValueError("bad iso_zone")
    rec["iso_zone"] = zone
    for key, limit in (("fw", 16), ("cal", 96), ("reset_reason", 16)):
        v = data.get(key, "")
        if not isinstance(v, str):
            raise ValueError("bad " + key)
        rec[key] = "".join(c for c in v[:limit] if c.isprintable())
    return rec


SCHEMA = """
CREATE TABLE IF NOT EXISTS readings(
  device TEXT, boot INTEGER, seq INTEGER, ts REAL,
  off_s REAL, idle_s REAL, active_s REAL, fault_s REAL,
  idle_wh REAL, active_wh REAL, amps REAL, vib_mg REAL,
  peak_hz REAL, state TEXT, anomaly INTEGER,
  PRIMARY KEY(device, boot, seq));
CREATE INDEX IF NOT EXISTS by_time ON readings(device, ts);
CREATE TABLE IF NOT EXISTS status(
  device TEXT PRIMARY KEY, last_seen REAL, last_ts REAL,
  idle_streak REAL DEFAULT 0, idle_alerted INTEGER DEFAULT 0,
  offline_alerted INTEGER DEFAULT 0, anomaly_alert_ts REAL DEFAULT 0,
  fault_alert_ts REAL DEFAULT 0);
CREATE TABLE IF NOT EXISTS events(
  id INTEGER PRIMARY KEY AUTOINCREMENT, device TEXT, start_ts REAL, end_ts REAL,
  seconds REAL DEFAULT 0, reason TEXT, alerted INTEGER DEFAULT 0, open INTEGER DEFAULT 1);
CREATE INDEX IF NOT EXISTS events_by_time ON events(device, start_ts);
CREATE TABLE IF NOT EXISTS digests(device TEXT, shift_start REAL, PRIMARY KEY(device, shift_start));
CREATE TABLE IF NOT EXISTS kv(key TEXT PRIMARY KEY, value REAL);
CREATE TABLE IF NOT EXISTS starts(
  device TEXT, boot INTEGER, n INTEGER, ts REAL, peak_a REAL, ramp_ms INTEGER, timed_out INTEGER,
  PRIMARY KEY(device, boot, n));
"""
# Columns added after the first release: (table, column, type)
MIGRATIONS = [
    ("readings", "detached_s", "REAL DEFAULT 0"), ("readings", "active_amps", "REAL DEFAULT 0"),
    ("readings", "active_mg", "REAL DEFAULT 0"), ("readings", "rssi", "INTEGER DEFAULT 0"),
    ("status", "detach_alert_ts", "REAL DEFAULT 0"), ("status", "wear_alert_ts", "REAL DEFAULT 0"),
    ("status", "wear", "TEXT DEFAULT ''"), ("status", "snooze_until", "REAL DEFAULT 0"),
    ("status", "pending_cmd", "TEXT DEFAULT ''"), ("status", "cal", "TEXT DEFAULT ''"),
    ("status", "fw", "TEXT DEFAULT ''"), ("status", "queued", "INTEGER DEFAULT 0"),
    ("readings", "setup_s", "REAL DEFAULT 0"), ("readings", "abandoned_s", "REAL DEFAULT 0"),
    ("readings", "conf", "REAL DEFAULT 0"), ("readings", "flags", "INTEGER DEFAULT 0"),
    ("readings", "cycle_count", "INTEGER DEFAULT 0"), ("readings", "last_cycle_ms", "INTEGER DEFAULT 0"),
    ("readings", "vib_low", "REAL DEFAULT 0"), ("readings", "vib_mid", "REAL DEFAULT 0"),
    ("readings", "vib_high", "REAL DEFAULT 0"), ("readings", "idle_sub", "TEXT DEFAULT ''"),
    ("status", "heap_free", "INTEGER DEFAULT 0"), ("status", "uptime_s", "INTEGER DEFAULT 0"),
    ("status", "reset_reason", "TEXT DEFAULT ''"),
    ("status", "flag_alert_1", "REAL DEFAULT 0"), ("status", "flag_alert_2", "REAL DEFAULT 0"),
    ("status", "flag_alert_4", "REAL DEFAULT 0"), ("status", "abandon_alert_ts", "REAL DEFAULT 0"),
    ("status", "last_state", "TEXT DEFAULT ''"), ("status", "last_flags", "INTEGER DEFAULT 0"),
    ("status", "peak_alert_ts", "REAL DEFAULT 0"),
    ("readings", "arc_s", "REAL DEFAULT 0"), ("readings", "heater_wh", "REAL DEFAULT 0"),
    ("readings", "vel_rms", "REAL DEFAULT 0"), ("readings", "iso_zone", "TEXT DEFAULT ''"),
    ("status", "profile", "TEXT DEFAULT ''"), ("status", "profile_want", "TEXT DEFAULT ''"),
    ("status", "flag_alert_8", "REAL DEFAULT 0"), ("status", "flag_alert_16", "REAL DEFAULT 0"),
]


class Monitor:
    def __init__(self, cfg, notifier):
        self.cfg = cfg
        self.notifier = notifier
        self.lock = threading.RLock()
        self.db = sqlite3.connect(cfg.db_path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript(SCHEMA)
        self.webhook = hooks.Webhook(cfg.webhook_url, cfg.webhook_secret)
        self.bot = chat.ChatBot(self, REASONS)
        for table, col, kind in MIGRATIONS:
            cols = {r[1] for r in self.db.execute(f"PRAGMA table_info({table})")}
            if col not in cols:
                self.db.execute(f"ALTER TABLE {table} ADD COLUMN {col} {kind}")
        self.db.commit()

    # ----- ingest and live rules -----

    def ingest(self, data, now=None):
        rec = validate(data)
        now = time.time() if now is None else now
        ts = now - rec.pop("age_s")
        dev = rec["device"]
        with self.lock, self.db:
            cur = self.db.execute(
                "INSERT OR IGNORE INTO readings(device,boot,seq,ts,off_s,idle_s,active_s,fault_s,"
                "idle_wh,active_wh,amps,vib_mg,peak_hz,state,anomaly,detached_s,active_amps,"
                "active_mg,rssi,setup_s,abandoned_s,conf,flags,cycle_count,last_cycle_ms,"
                "vib_low,vib_mid,vib_high,idle_sub,arc_s,heater_wh,vel_rms,iso_zone) VALUES "
                "(:device,:boot,:seq,:ts,:off_s,:idle_s,"
                ":active_s,:fault_s,:idle_wh,:active_wh,:amps,:vib_mg,:peak_hz,:state,:anomaly,"
                ":detached_s,:active_amps,:active_mg,:rssi,:setup_s,:abandoned_s,:conf,:flags,"
                ":cycle_count,:last_cycle_ms,:vib_low_hz,:vib_mid_hz,:vib_high_hz,:idle_sub,"
                ":arc_s,:heater_wh,:vel_rms_mm_s,:iso_zone)",
                {**rec, "ts": ts})
            if rec["starts"] > 0:   # each motor start the firmware measured, once
                self.db.execute("INSERT OR IGNORE INTO starts VALUES (?,?,?,?,?,?,?)",
                                (dev, rec["boot"], int(rec["starts"]), ts, rec["inrush_peak_a"],
                                 int(rec["ramp_ms"]), rec["ramp_timeout"]))
            self.db.execute("INSERT OR IGNORE INTO status(device,last_seen,last_ts) "
                            "VALUES (?,?,0)", (dev, now))
            st = self.db.execute("SELECT * FROM status WHERE device=?", (dev,)).fetchone()
            self.db.execute("UPDATE status SET last_seen=?, offline_alerted=0, cal=?, fw=?, "
                            "queued=?, heap_free=?, uptime_s=?, reset_reason=?, "
                            "profile=CASE WHEN ?='' THEN profile ELSE ? END WHERE device=?",
                            (now, rec["cal"], rec["fw"], int(rec["queued"]), int(rec["heap_free"]),
                             int(rec["uptime_s"]), rec["reset_reason"], rec["profile"], rec["profile"], dev))
            if cur.rowcount and ts > st["last_ts"]:  # new and in order
                self._rules(rec, st, ts, now)

    def _rules(self, rec, st, ts, now):
        cfg, dev = self.cfg, rec["device"]
        m = cfg.machine(dev)
        total = sum(rec[k] for k in ("off_s", "idle_s", "active_s", "fault_s", "detached_s"))
        idle = (rec["active_s"] == 0 and rec["state"] == "IDLE"
                and total > 0 and rec["idle_s"] >= 0.8 * total)
        paid = m.paid(ts - total / 2, cfg.tz)
        gap = ts - st["last_ts"] > total + 120
        fresh = now - ts < 300  # no alerts for old, back-filled data
        ev = self.db.execute("SELECT * FROM events WHERE device=? AND open=1 "
                             "ORDER BY id DESC LIMIT 1", (dev,)).fetchone()
        if ev and (gap or not idle or not paid):
            self.db.execute("UPDATE events SET open=0, end_ts=? WHERE id=?",
                            (st["last_ts"] if gap else ts - total + rec["idle_s"] * (idle and paid),
                             ev["id"]))
            ev = None
        setup = idle and rec["setup_s"] >= 0.5 * rec["idle_s"]   # an operator is at the machine
        if idle and paid:
            if ev is None:
                cur = self.db.execute("INSERT INTO events(device,start_ts,end_ts,seconds) "
                                      "VALUES (?,?,?,0)", (dev, ts - rec["idle_s"], ts))
                ev = self.db.execute("SELECT * FROM events WHERE id=?", (cur.lastrowid,)).fetchone()
            seconds = ev["seconds"] + rec["idle_s"]
            reason = ev["reason"]
            if setup and not reason:   # knocks of tools and fixtures: changeover, not waste
                reason = "Setup"
                self.db.execute("UPDATE events SET reason='Setup' WHERE id=?", (ev["id"],))
            abandoned = rec["abandoned_s"] > 0 or rec["idle_sub"] == "IDLE_ABANDONED"
            level = oee.ladder_level(cfg.ladder, seconds)
            if abandoned and not reason:    # nobody there: straight to the first person-rung
                level = max(level, next((i + 1 for i, r in enumerate(cfg.ladder)
                                         if r["role"] != "dashboard"), 0))
            reached = ev["alerted"]
            if level > reached and not reason:
                for i in range(reached, level):
                    rung = cfg.ladder[i]
                    if rung["role"] == "dashboard" or not (fresh and now >= st["snooze_until"]):
                        continue   # the dashboard rung shows a banner, it sends nothing
                    lead = "idle and unattended (no one has touched it)" if abandoned else "idle"
                    if rung["role"] == "manager":
                        lead = "STILL " + lead + ", nobody has given a reason"
                    self.notifier.send(
                        f"{m.name}: {lead} for {int(seconds // 60)} min during the shift "
                        f"({rec['amps']:.1f} A, about {cfg.currency}"
                        f"{seconds / 3600 * m.cost_per_hour:.0f} so far). Tag a reason on the dashboard "
                        f"or reply here with one, e.g. 'tool change'. [#{ev['id']}]", rung["role"])
                reached = level
            self.db.execute("UPDATE events SET seconds=?, end_ts=?, alerted=? WHERE id=?",
                            (seconds, ts, reached, ev["id"]))

        anomaly_ts, fault_ts, detach_ts = (st["anomaly_alert_ts"], st["fault_alert_ts"],
                                           st["detach_alert_ts"])
        if rec["anomaly"] and fresh and now - anomaly_ts > 6 * 3600:
            self.notifier.send(f"{m.name}: idle vibration has risen well above its healthy "
                               "baseline. Inspect bearings, belt and mounting.")
            anomaly_ts = now
        if rec["state"] == "FAULT" and fresh and now - fault_ts > 6 * 3600:
            self.notifier.send(f"{m.name}: sensor fault. Check the accelerometer cable and the CT "
                               "plug. Idle time is not being counted.")
            fault_ts = now
        if rec["state"] == "DETACHED" and fresh and now - detach_ts > 6 * 3600:
            self.notifier.send(f"{m.name}: vibration sensor has moved or fallen off its mounting. "
                               "Refit it at the marked spot; recalibrate if it moved.")
            detach_ts = now
        kw = oee.kw_of(rec["active_wh"], rec["idle_wh"], rec["active_s"], rec["idle_s"])
        peak_ts = st["peak_alert_ts"]
        if m.peak_kw > 0 and kw is not None and kw > m.peak_kw and fresh and now - peak_ts > 1800:
            self.notifier.send(f"{m.name}: drawing {kw:.1f} kW, above its {m.peak_kw:g} kW limit. "
                               "Check for a jam, a missing phase or a heavier cut than planned.")
            peak_ts = now
        # physics fault matrix: each flag has its own cool-down
        for bit, text in FLAG_TEXT.items():
            col = f"flag_alert_{bit}"
            if rec["flags"] & bit and fresh and now - st[col] > FLAG_REPEAT_S[bit]:
                self.notifier.send(f"{m.name}: {text}")
                self.db.execute(f"UPDATE status SET {col}=? WHERE device=?", (now, dev))
        if fresh:
            self._emit_changes(m, rec, st, ts)
        self.db.execute(
            "UPDATE status SET last_ts=?, anomaly_alert_ts=?, fault_alert_ts=?, "
            "detach_alert_ts=?, peak_alert_ts=?, last_state=?, last_flags=? WHERE device=?",
            (ts, anomaly_ts, fault_ts, detach_ts, peak_ts, rec["state"], rec["flags"], dev))

    def _emit_changes(self, m, rec, st, ts):
        """One webhook event per state change and per fault change."""
        if not self.webhook.url:
            return
        base = {"device": m.device, "machine": m.name, "ts": round(ts, 1), "amps": rec["amps"],
                "conf": rec["conf"], "idle_sub": rec["idle_sub"]}
        if st["last_state"] and st["last_state"] != rec["state"]:
            self.webhook.emit({**base, "type": "state_change", "from": st["last_state"], "to": rec["state"]})
        new = rec["flags"] & ~st["last_flags"]
        cleared = st["last_flags"] & ~rec["flags"]
        for bit, name in FLAG_NAMES.items():
            if new & bit:
                self.webhook.emit({**base, "type": "fault", "fault": name, "active": True})
            if cleared & bit:
                self.webhook.emit({**base, "type": "fault", "fault": name, "active": False})
        if rec["state"] in ("FAULT", "DETACHED") and st["last_state"] != rec["state"]:
            self.webhook.emit({**base, "type": "fault", "fault": rec["state"], "active": True})

    # ----- periodic checks -----

    def check_offline(self, now=None):
        now = time.time() if now is None else now
        with self.lock, self.db:
            rows = self.db.execute(
                "SELECT device FROM status WHERE offline_alerted=0 AND last_seen<?",
                (now - self.cfg.offline_s,)).fetchall()
            for r in rows:
                m = self.cfg.machine(r["device"])
                if not m.paid(now, self.cfg.tz):
                    continue
                self.notifier.send(f"{m.name}: monitor has stopped reporting "
                                   "(power or Wi-Fi).")
                self.db.execute("UPDATE status SET offline_alerted=1 WHERE device=?",
                                (r["device"],))

    def shift_totals(self, dev, start, end):
        m = self.cfg.machine(dev)
        rows = self.db.execute(
            "SELECT * FROM readings WHERE device=? AND ts>? AND ts<=? ORDER BY ts",
            (dev, start, end + 60)).fetchall()
        t = {"active": 0.0, "idle": 0.0, "off": 0.0, "fault": 0.0, "idle_kwh": 0.0, "paid": 0.0,
             "setup": 0.0, "abandoned": 0.0, "cycles": 0, "flags": 0}
        for r in rows:
            if not m.paid(r["ts"] - 1, self.cfg.tz):
                continue
            t["active"] += r["active_s"]
            t["idle"] += r["idle_s"]
            t["off"] += r["off_s"]
            t["fault"] += r["fault_s"] + (r["detached_s"] or 0)
            t["idle_kwh"] += r["idle_wh"] / 1000
            t["setup"] += r["setup_s"] or 0
            t["abandoned"] += r["abandoned_s"] or 0
            t["cycles"] += r["cycle_count"] or 0
            t["flags"] |= r["flags"] or 0
        t["idle_cost"] = t["idle"] / 3600 * m.cost_per_hour
        t["seen"] = sum(t[k] for k in ("active", "idle", "off", "fault"))
        return t

    def downtime(self, dev, start, end):
        rows = self.db.execute(
            "SELECT COALESCE(reason,'Untagged') reason, SUM(seconds) s, COUNT(*) n, MAX(seconds) longest "
            "FROM events WHERE device=? AND start_ts>=? AND start_ts<? GROUP BY 1 ORDER BY s DESC",
            (dev, start, end)).fetchall()
        return [dict(r) for r in rows]

    def digest_text(self, devices, start, end):
        tz, cur = self.cfg.tz, self.cfg.currency
        s, e = datetime.fromtimestamp(start, tz), datetime.fromtimestamp(end, tz)
        lines = [f"End of shift {s:%a %d %b %H:%M}-{e:%H:%M}"]
        total_cost = 0.0
        for dev in devices:
            m = self.cfg.machine(dev)
            t = self.shift_totals(dev, start, end)
            total_cost += t["idle_cost"]
            paid = max(t["seen"], 1)
            line = (f"{m.name}: {100 * t['active'] / paid:.0f}% working, idle "
                    f"{t['idle'] / 3600:.1f} h ({cur}{t['idle_cost']:,.0f})")
            if t["setup"] > 60:
                line += f", setup {t['setup'] / 60:.0f} min"
            if t["abandoned"] > 60:
                line += f", unattended idle {t['abandoned'] / 60:.0f} min"
            if t["cycles"]:
                line += f", {t['cycles']} parts"
            if t["flags"]:
                line += ", flags: " + "/".join(n for b, n in FLAG_NAMES.items() if t["flags"] & b)
            if t["fault"] > 60:
                line += f", sensor fault {t['fault'] / 60:.0f} min"
            unseen = (end - start) - t["seen"]
            if unseen > 600:
                line += f", no data {unseen / 60:.0f} min"
            top = self.downtime(dev, start, end)[:2]
            if top:
                line += ". Downtime: " + ", ".join(f"{d['reason']} {d['s'] / 60:.0f} min" for d in top)
            lines.append(line)
        lines.append(f"Idle cost this shift: {cur}{total_cost:,.0f}")
        return "\n".join(lines)

    def send_digests(self, now=None):
        """End-of-shift summary, once per shift, grouped by shift end."""
        now = time.time() if now is None else now
        due = {}
        with self.lock, self.db:
            devices = [r["device"] for r in self.db.execute("SELECT device FROM status")]
            for dev in devices:
                hit = self.cfg.machine(dev).shift_at(now - 600, self.cfg.tz)
                if not hit or hit[2] > now:
                    continue
                if self.db.execute("SELECT 1 FROM digests WHERE device=? AND shift_start=?",
                                   (dev, hit[1])).fetchone():
                    continue
                self.db.execute("INSERT INTO digests VALUES (?,?)", (dev, hit[1]))
                due.setdefault((hit[1], hit[2]), []).append(dev)
            for (start, end), devs in sorted(due.items()):
                self.notifier.send(self.digest_text(sorted(devs), start, end))
        return len(due)

    def check_wear(self, now=None):
        """Flags drift of ACTIVE vibration or current above a 7-day baseline."""
        now = time.time() if now is None else now
        tz, ratio = self.cfg.tz, self.cfg.wear_ratio
        found = {}
        with self.lock, self.db:
            devices = [r["device"] for r in self.db.execute("SELECT device FROM status")]
            for dev in devices:
                rows = self.db.execute(
                    "SELECT ts, active_s, active_amps, active_mg FROM readings WHERE device=? "
                    "AND ts>? AND active_s>0 AND active_mg>0", (dev, now - 8 * 86400)).fetchall()
                days, recent = {}, [0.0, 0.0, 0.0]
                for r in rows:
                    w = r["active_s"]
                    if r["ts"] > now - 4 * 3600:
                        recent[0] += w
                        recent[1] += w * r["active_mg"]
                        recent[2] += w * r["active_amps"]
                    elif r["ts"] < now - 86400:
                        d = days.setdefault(datetime.fromtimestamp(r["ts"], tz).date(), [0, 0, 0])
                        d[0] += w
                        d[1] += w * r["active_mg"]
                        d[2] += w * r["active_amps"]
                daily = [(d[1] / d[0], d[2] / d[0]) for d in days.values() if d[0] >= 1800]
                note = ""
                if len(daily) >= 3 and recent[0] >= 1800:
                    base_mg = statistics.median(x[0] for x in daily)
                    base_a = statistics.median(x[1] for x in daily)
                    mg, amps = recent[1] / recent[0], recent[2] / recent[0]
                    parts = []
                    if base_mg > 0 and mg > base_mg * (1 + ratio):
                        parts.append(f"vibration {100 * (mg / base_mg - 1):.0f}% above")
                    if base_a > 0 and amps > base_a * (1 + ratio):
                        parts.append(f"current {100 * (amps / base_a - 1):.0f}% above")
                    if parts:
                        note = " and ".join(parts) + " its 7-day working baseline"
                st = self.db.execute("SELECT wear_alert_ts FROM status WHERE device=?",
                                     (dev,)).fetchone()
                if note and now - st["wear_alert_ts"] > 86400:
                    self.notifier.send(f"{self.cfg.machine(dev).name}: maintenance watch: {note} "
                                       "for the last 4 h. Check tool wear, bearings and belts.")
                    self.db.execute("UPDATE status SET wear_alert_ts=? WHERE device=?", (now, dev))
                self.db.execute("UPDATE status SET wear=? WHERE device=?", (note, dev))
                if note:
                    found[dev] = note
        return found

    # ----- dashboard actions -----

    def set_command(self, dev, cmd):
        if cmd not in COMMANDS and not (isinstance(cmd, str) and cmd.startswith("profile:")
                                        and cmd[8:] in profiles.PROFILES):
            raise ValueError("bad command")
        with self.lock, self.db:
            if not self.db.execute("UPDATE status SET pending_cmd=? WHERE device=?",
                                   (cmd, dev)).rowcount:
                raise KeyError(dev)

    def set_profile(self, dev, pid):
        """Setup wizard: remember the choice and send it to the device, which switches,
        sets its accelerometer range and asks for the 3 calibration steps."""
        if pid not in profiles.PROFILES:
            raise ValueError("bad profile")
        with self.lock, self.db:
            if not self.db.execute("UPDATE status SET profile_want=?, pending_cmd=? WHERE device=?",
                                   (pid, "profile:" + pid, dev)).rowcount:
                raise KeyError(dev)

    def profile_of(self, dev, st=None):
        """factory.json > the wizard's choice > what the device reports > GENERIC."""
        m = self.cfg.machine(dev)
        if m.profile:
            return profiles.get(m.profile)
        if st is None:
            st = self.db.execute("SELECT * FROM status WHERE device=?", (dev,)).fetchone()
        if st:
            return profiles.get(st["profile_want"] or st["profile"])
        return profiles.GENERIC

    def machine_kpis(self, dev, now, prof, st=None):
        """Sums for the profile-native KPIs, this shift (or today)."""
        m = self.cfg.machine(dev)
        start, _ = self._window(m, now)
        rows = self._paid_rows(dev, start, now)
        o = self.oee_machine(dev, now)
        week = [dict(r) for r in self.db.execute(
            "SELECT * FROM readings WHERE device=? AND ts>?", (dev, now - 7 * 86400))]
        night = [r for r in week if not m.paid(r["ts"] - 1, self.cfg.tz)]
        night_kwh = sum(r["active_wh"] for r in night) / 1000
        span_days = min(7.0, max(1.0, (now - min(r["ts"] for r in week)) / 86400)) if week else 7.0
        best = self.db.execute(
            "SELECT MIN(last_cycle_ms) b FROM readings WHERE device=? AND ts>? AND last_cycle_ms>0 "
            "AND state='ACTIVE'", (dev, now - 7 * 86400)).fetchone()["b"]
        last_vel = self.db.execute(
            "SELECT vel_rms FROM readings WHERE device=? AND vel_rms>0 AND ts>? ORDER BY ts DESC LIMIT 1",
            (dev, now - 2 * self.cfg.heartbeat_s)).fetchone()
        heater_kwh = sum(r["heater_wh"] or 0 for r in rows) / 1000
        data = {
            "active_s": sum(r["active_s"] for r in rows), "idle_s": sum(r["idle_s"] for r in rows),
            "parts": o["parts"], "avg_cycle_s": o["avg_cycle_s"], "oee": o["oee"]["oee"],
            "golden_cycle_s": m.target_cycle_s or (best / 1000 if best else None),
            "arc_s": sum(r["arc_s"] or 0 for r in rows),
            "heater_kwh": heater_kwh, "heater_cost": heater_kwh * m.tariff,
            "leak_cost_month": night_kwh / span_days * 30 * m.tariff,
            "setup_s": sum(r["setup_s"] or 0 for r in rows),
            "abandoned_s": sum(r["abandoned_s"] or 0 for r in rows),
            "vel_mm_s": last_vel["vel_rms"] if last_vel else 0,
        }
        return profiles.kpis(prof, data, self.cfg.currency)

    def take_command(self, dev):
        with self.lock, self.db:
            r = self.db.execute("SELECT pending_cmd FROM status WHERE device=?", (dev,)).fetchone()
            if not r or not r["pending_cmd"]:
                return None
            self.db.execute("UPDATE status SET pending_cmd='' WHERE device=?", (dev,))
            return r["pending_cmd"]

    def tag(self, event_id, reason):
        if reason not in REASONS:
            raise ValueError("bad reason")
        with self.lock, self.db:
            if not self.db.execute("UPDATE events SET reason=? WHERE id=?",
                                   (reason, event_id)).rowcount:
                raise KeyError(event_id)

    def snooze(self, dev, mins, now=None):
        now = time.time() if now is None else now
        if not 0 <= mins <= 24 * 60:
            raise ValueError("bad minutes")
        with self.lock, self.db:
            if not self.db.execute("UPDATE status SET snooze_until=? WHERE device=?",
                                   (now + mins * 60, dev)).rowcount:
                raise KeyError(dev)

    # ----- views -----

    def _midnight(self, now):
        return datetime.fromtimestamp(now, self.cfg.tz).replace(
            hour=0, minute=0, second=0, microsecond=0).timestamp()

    def fleet(self, now=None):
        now = time.time() if now is None else now
        cfg, midnight = self.cfg, self._midnight(now)
        out = []
        with self.lock:
            status = {r["device"]: r for r in self.db.execute("SELECT * FROM status")}
            for dev in sorted(set(status) | set(cfg.machines)):
                m, st = cfg.machine(dev), status.get(dev)
                last = self.db.execute("SELECT * FROM readings WHERE device=? ORDER BY ts DESC "
                                       "LIMIT 1", (dev,)).fetchone()
                online = bool(st) and now - st["last_seen"] < cfg.heartbeat_s
                shift = m.shift_at(now, cfg.tz)
                start = shift[1] if shift else midnight
                end = shift[2] if shift else midnight + 86400
                totals = self.shift_totals(dev, start, now) if st else None
                ev = self.db.execute("SELECT * FROM events WHERE device=? AND open=1 ORDER BY id "
                                     "DESC LIMIT 1", (dev,)).fetchone()
                segs = []
                for r in self.db.execute(
                        "SELECT ts, state, off_s+idle_s+active_s+fault_s+COALESCE(detached_s,0) d "
                        "FROM readings WHERE device=? AND ts>? ORDER BY ts", (dev, start)):
                    a = max(r["ts"] - r["d"], start)
                    if segs and segs[-1][2] == r["state"] and a - segs[-1][1] < 90:
                        segs[-1][1] = r["ts"]
                    else:
                        segs.append([a, r["ts"], r["state"]])
                prof = self.profile_of(dev, st)
                state = (last["state"] if last else "OFF") if online else "OFFLINE"
                out.append({
                    "device": dev, "name": m.name,
                    "state": state,
                    "state_label": profiles.label(prof, state),
                    "profile": prof["id"], "profile_name": prof["name"],
                    "profile_reported": (st["profile"] or "GENERIC") if st else "",
                    "profile_pending": bool(st and st["profile_want"] and
                                            st["profile_want"] != (st["profile"] or "GENERIC")),
                    "kpis": self.machine_kpis(dev, now, prof, st) if st else [],
                    "last_seen_s": round(now - st["last_seen"]) if st else None,
                    "amps": last["amps"] if last else 0, "vib_mg": last["vib_mg"] if last else 0,
                    "peak_hz": last["peak_hz"] if last else 0, "rssi": last["rssi"] if last else 0,
                    "anomaly": bool(last and last["anomaly"]),
                    "conf": last["conf"] if last else 0,
                    "flags": [n for b, n in FLAG_NAMES.items() if last and last["flags"] & b],
                    "idle_sub": (last["idle_sub"] if last else "") if online else "",
                    "cycles": totals["cycles"] if totals else 0,
                    "last_start": self._last_start(dev),
                    "last_cycle_s": round((last["last_cycle_ms"] or 0) / 1000, 1) if last else 0,
                    "bands": {"low": last["vib_low"], "mid": last["vib_mid"], "high": last["vib_high"]}
                             if last else {"low": 0, "mid": 0, "high": 0},
                    "health": {"heap_free": st["heap_free"], "uptime_s": st["uptime_s"],
                               "reset_reason": st["reset_reason"], "rssi": last["rssi"] if last else 0}
                              if st else None,
                    "in_shift": bool(shift), "paid_now": m.paid(now, cfg.tz),
                    "shift": {"name": shift[0].name, "start": start, "end": end} if shift else None,
                    "cost_per_hour": m.cost_per_hour,
                    "totals": totals,
                    "open_idle": dict(ev) if ev else None,
                    "cal": st["cal"] if st else "", "fw": st["fw"] if st else "",
                    "queued": st["queued"] if st else 0,
                    "wear": st["wear"] if st else "",
                    "snoozed_min": round(max(0, st["snooze_until"] - now) / 60) if st else 0,
                    "pending_cmd": st["pending_cmd"] if st else "",
                    "timeline": [{"from": a, "to": b, "state": s} for a, b, s in segs],
                })
        return {"now": now, "currency": cfg.currency, "reasons": REASONS, "machines": out}

    def _last_start(self, dev):
        r = self.db.execute("SELECT * FROM starts WHERE device=? ORDER BY ts DESC LIMIT 1", (dev,)).fetchone()
        return ({"ts": r["ts"], "peak_a": r["peak_a"], "ramp_ms": r["ramp_ms"], "timed_out": bool(r["timed_out"])}
                if r else None)

    def starts(self, days=1, now=None, device=None):
        now = time.time() if now is None else now
        q = "SELECT * FROM starts WHERE ts>?" + (" AND device=?" if device else "") + " ORDER BY ts DESC LIMIT 500"
        args = (now - days * 86400,) + ((device,) if device else ())
        with self.lock:
            return [dict(r) for r in self.db.execute(q, args)]

    def events(self, days=1, now=None):
        now = time.time() if now is None else now
        with self.lock:
            return [dict(r) for r in self.db.execute(
                "SELECT * FROM events WHERE start_ts>? ORDER BY start_ts DESC LIMIT 500",
                (now - days * 86400,))]

    def pareto(self, days=7, now=None):
        now = time.time() if now is None else now
        out = {}
        with self.lock:
            for r in self.db.execute(
                    "SELECT device, COALESCE(reason,'Untagged') reason, SUM(seconds) s FROM events "
                    "WHERE start_ts>? GROUP BY 1,2 ORDER BY 1, s DESC", (now - days * 86400,)):
                out.setdefault(r["device"], []).append({"reason": r["reason"], "seconds": r["s"]})
        return out

    # ----- OEE, energy, wallboard, operator page, backup -----

    def _window(self, m, now):
        shift = m.shift_at(now, self.cfg.tz)
        return (shift[1] if shift else self._midnight(now)), shift

    def _paid_rows(self, dev, start, end):
        m = self.cfg.machine(dev)
        rows = self.db.execute("SELECT * FROM readings WHERE device=? AND ts>? AND ts<=? ORDER BY ts",
                               (dev, start, end + 60)).fetchall()
        return [dict(r) for r in rows if m.paid(r["ts"] - 1, self.cfg.tz)]

    def oee_machine(self, dev, now):
        m = self.cfg.machine(dev)
        start, shift = self._window(m, now)
        rows = self._paid_rows(dev, start, now)
        run = sum(r["active_s"] for r in rows)
        seen = sum(r["active_s"] + r["idle_s"] + r["off_s"] for r in rows)   # not faults: unknown
        parts = sum(r["cycle_count"] or 0 for r in rows)
        stops = oee.find_stops(rows)
        e = oee.energy_figures(rows, m.tariff)
        last = self.db.execute("SELECT * FROM readings WHERE device=? ORDER BY ts DESC LIMIT 1",
                               (dev,)).fetchone()
        kw_now = None
        if last and now - last["ts"] < self.cfg.heartbeat_s * 2:
            kw_now = oee.kw_of(last["active_wh"], last["idle_wh"], last["active_s"], last["idle_s"])
        idle = sum(r["idle_s"] for r in rows)
        return {"device": dev, "name": m.name, "shift": shift[0].name if shift else None,
                "from": start, "planned_s": seen, "run_s": run, "parts": parts,
                "avg_cycle_s": oee.avg_cycle_s(run, parts), "target_cycle_s": m.target_cycle_s,
                "oee": oee.oee_figures(seen, run, parts, m.target_cycle_s),
                "stops": oee.stop_summary(stops), "stop_list": stops[-10:],
                "idle_cost": idle / 3600 * m.cost_per_hour, "energy": e,
                "kw_now": kw_now, "tariff": m.tariff, "peak_kw": m.peak_kw}

    def oee_all(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            devs = [r["device"] for r in self.db.execute("SELECT device FROM status ORDER BY device")]
            ms = [self.oee_machine(d, now) for d in devs]
        planned = sum(m["planned_s"] for m in ms)
        weighted = sum(m["oee"]["oee"] * m["planned_s"] for m in ms if m["oee"]["oee"] is not None)
        keys = ("kwh_active", "kwh_idle", "kwh_total", "cost_active", "cost_idle", "cost_total",
                "kwh_unattended", "cost_unattended")
        energy = {k: sum(m["energy"][k] for m in ms) for k in keys}
        energy["idle_share"] = energy["kwh_idle"] / energy["kwh_total"] if energy["kwh_total"] else 0.0
        energy["peak_kw"] = max([m["energy"]["peak_kw"] for m in ms] or [0.0])
        return {"now": now, "currency": self.cfg.currency, "machines": ms,
                "plant_oee": weighted / planned if planned > 0 else None,
                "idle_cost": sum(m["idle_cost"] for m in ms), "energy": energy,
                "kw_now": sum(m["kw_now"] or 0 for m in ms)}

    def check_peak_demand(self, now=None):
        """Plant-wide demand alert: the machines' latest kW added up against PEAK_DEMAND_KW."""
        now = time.time() if now is None else now
        limit = self.cfg.plant_peak_kw
        if limit <= 0:
            return False
        with self.lock, self.db:
            total = 0.0
            for r in self.db.execute("SELECT device FROM status WHERE last_seen>?",
                                     (now - self.cfg.heartbeat_s,)):
                last = self.db.execute("SELECT * FROM readings WHERE device=? ORDER BY ts DESC LIMIT 1",
                                       (r["device"],)).fetchone()
                total += (oee.kw_of(last["active_wh"], last["idle_wh"], last["active_s"], last["idle_s"])
                          or 0) if last else 0
            prev = self.db.execute("SELECT value FROM kv WHERE key='plant_peak_alert'").fetchone()
            if total > limit and now - (prev["value"] if prev else 0) > 1800:
                self.notifier.send(f"Plant demand is {total:.0f} kW, above the {limit:g} kW limit. "
                                   "Stagger machine starts or switch off idle machines.", "supervisor")
                self.db.execute("INSERT OR REPLACE INTO kv VALUES('plant_peak_alert', ?)", (now,))
                return True
        return False

    def tv(self, now=None):
        """Compact wallboard (andon) data."""
        now = time.time() if now is None else now
        fleet = self.fleet(now)
        plant = self.oee_all(now)
        by_dev = {m["device"]: m for m in plant["machines"]}
        out, attention = [], 0
        for m in fleet["machines"]:
            o = by_dev.get(m["device"])
            idle_s = m["open_idle"]["seconds"] if m["open_idle"] else 0
            level = oee.ladder_level(self.cfg.ladder, idle_s) if m["open_idle"] and not m["open_idle"]["reason"] else 0
            alarm = m["state"] in ("FAULT", "DETACHED", "OFFLINE") or bool(m["flags"]) or level >= 2
            attention += alarm
            out.append({"device": m["device"], "name": m["name"], "state": m["state"], "flags": m["flags"],
                        "idle_s": idle_s, "level": level, "alarm": alarm,
                        "reason": m["open_idle"]["reason"] if m["open_idle"] else None,
                        "oee": o["oee"]["oee"] if o else None, "parts": o["parts"] if o else 0,
                        "kw": o["kw_now"] if o else None, "idle_sub": m["idle_sub"]})
        return {"now": now, "currency": self.cfg.currency, "machines": out, "attention": attention,
                "plant_oee": plant["plant_oee"], "idle_cost": plant["idle_cost"],
                "kwh": plant["energy"]["kwh_total"], "kw_now": plant["kw_now"]}

    def mobile_token(self, dev):
        return sign(self.cfg.api_key, b"m:" + dev.encode())[:20]

    def mobile_ok(self, dev, token):
        return bool(self.cfg.api_key) and DEVICE_RE.fullmatch(dev or "") is not None and \
            hmac.compare_digest(self.mobile_token(dev), token or "")

    def _stop_to_tag(self, dev, now):
        ev = self.db.execute("SELECT * FROM events WHERE device=? AND (open=1 OR end_ts>?) "
                             "ORDER BY id DESC LIMIT 1", (dev, now - 4 * 3600)).fetchone()
        return ev

    def mobile_view(self, dev, now=None):
        now = time.time() if now is None else now
        with self.lock:
            f = next((m for m in self.fleet(now)["machines"] if m["device"] == dev), None)
            if f is None:
                raise KeyError(dev)
            ev = self._stop_to_tag(dev, now)
        return {"device": dev, "name": f["name"], "state": f["state"], "flags": f["flags"],
                "event": ({"id": ev["id"], "seconds": ev["seconds"], "reason": ev["reason"],
                           "open": bool(ev["open"])} if ev else None), "reasons": list(REASONS)}

    def mobile_tag(self, dev, reason, now=None):
        now = time.time() if now is None else now
        with self.lock:
            ev = self._stop_to_tag(dev, now)
            if not ev:
                raise KeyError(dev)
            self.tag(ev["id"], reason)
            return ev["id"]

    def backup_bytes(self):
        """A consistent copy of the database (SQLite online backup), as bytes."""
        fd, path = tempfile.mkstemp(suffix=".db")
        os.close(fd)
        try:
            dst = sqlite3.connect(path)
            try:
                with self.lock:
                    self.db.backup(dst)
            finally:
                dst.close()
            with open(path, "rb") as fh:
                return fh.read()
        finally:
            os.unlink(path)

    def export_csv(self, kind, days, now=None):
        now = time.time() if now is None else now
        buf = io.StringIO()
        w = csv.writer(buf)
        tz = self.cfg.tz
        with self.lock:
            if kind == "events":
                w.writerow(["machine", "start", "end", "idle_minutes", "reason", "idle_cost"])
                for r in self.db.execute("SELECT * FROM events WHERE start_ts>? ORDER BY start_ts",
                                         (now - days * 86400,)):
                    m = self.cfg.machine(r["device"])
                    w.writerow([r["device"], datetime.fromtimestamp(r["start_ts"], tz).isoformat(),
                                datetime.fromtimestamp(r["end_ts"] or r["start_ts"], tz).isoformat(),
                                round(r["seconds"] / 60, 1), r["reason"] or "",
                                round(r["seconds"] / 3600 * m.cost_per_hour, 2)])
            else:
                cols = ["device", "ts", "state", "off_s", "idle_s", "active_s", "fault_s",
                        "detached_s", "idle_wh", "active_wh", "amps", "vib_mg", "peak_hz",
                        "active_amps", "active_mg", "rssi", "anomaly", "setup_s", "abandoned_s",
                        "conf", "flags", "cycle_count", "last_cycle_ms", "vib_low", "vib_mid",
                        "vib_high", "idle_sub"]
                w.writerow(["time"] + cols)
                for r in self.db.execute(f"SELECT {','.join(cols)} FROM readings WHERE ts>? "
                                         "ORDER BY ts", (now - days * 86400,)):
                    w.writerow([datetime.fromtimestamp(r["ts"], tz).isoformat()] + list(r))
        return buf.getvalue()


# ---------- HTTP ----------

def sign(secret, payload):
    """HMAC-SHA256 as lower-case hex: what the firmware sends in X-Signature."""
    if isinstance(secret, str):
        secret = secret.encode()
    return hmac.new(secret, payload, hashlib.sha256).hexdigest()


def device_authorised(cfg, headers, payload):
    if not cfg.api_key:
        return False
    sig = headers.get("X-Signature", "")
    if sig:
        return hmac.compare_digest(sig.lower().encode(), sign(cfg.api_key, payload).encode())
    if cfg.require_signature:
        return False
    key = headers.get("X-Api-Key", "")
    return hmac.compare_digest(key.encode(), cfg.api_key.encode())


def make_handler(monitor):
    cfg = monitor.cfg
    pages = {}
    for name in ("dashboard", "tv", "mobile"):
        with open(os.path.join(HERE, name + ".html"), "rb") as fh:
            pages[name] = fh.read()
    page = pages["dashboard"]

    class Handler(BaseHTTPRequestHandler):
        timeout = 20

        def _reply(self, code, body=b"", ctype="text/plain", extra=None):
            if isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._reply(code, json.dumps(obj), "application/json")

        def _logged_in(self):
            header = self.headers.get("Authorization", "")
            if not header.startswith("Basic "):
                return False
            try:
                _, password = base64.b64decode(header[6:]).decode().split(":", 1)
            except (ValueError, UnicodeDecodeError):
                return False
            return hmac.compare_digest(password.encode(), cfg.password.encode())

        def _device_ok(self, payload):
            """A signed request (X-Signature = HMAC-SHA256 of the payload, keyed with the API
            key, which then never crosses the wire) or, unless REQUIRE_SIGNATURE is set, the
            plain X-Api-Key of the first firmware versions."""
            return device_authorised(cfg, self.headers, payload)

        def _raw_body(self, limit=4096):
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= limit:
                raise ValueError("bad length")
            return self.rfile.read(length)

        def _body(self, limit=4096):
            return json.loads(self._raw_body(limit))

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            q = urllib.parse.parse_qs(url.query)
            if url.path == "/api/command":  # polled by devices
                dev = q.get("device", [""])[0]
                if not DEVICE_RE.fullmatch(dev):
                    return self._reply(400, "bad device")
                if not self._device_ok(b"cmd:" + dev.encode()):
                    return self._reply(401)
                return self._json({"cmd": monitor.take_command(dev)})
            # Pages reached without the dashboard password. Each carries its own narrow token.
            if url.path in ("/tv", "/api/tv") and cfg.tv_token and hmac.compare_digest(
                    q.get("token", [""])[0].encode(), cfg.tv_token.encode()):
                return (self._reply(200, pages["tv"], "text/html") if url.path == "/tv"
                        else self._json(monitor.tv()))
            mm = re.fullmatch(r"/(m|api/m)/([A-Za-z0-9_-]{1,32})", url.path)
            if mm:
                dev = mm.group(2)
                if not monitor.mobile_ok(dev, q.get("t", [""])[0]):
                    return self._reply(403, "bad link: scan the label on the machine again")
                if mm.group(1) == "m":
                    return self._reply(200, pages["mobile"], "text/html")
                try:
                    return self._json(monitor.mobile_view(dev))
                except KeyError:
                    return self._reply(404, "unknown machine")
            if url.path == "/api/whatsapp":
                return self._whatsapp_verify(q)
            if not self._logged_in():
                return self._reply(401, extra={"WWW-Authenticate": 'Basic realm="monitor"'})
            try:
                days = min(max(float(q.get("days", ["1"])[0]), 0.01), 366)
            except ValueError:
                return self._reply(400, "bad days")
            if url.path == "/":
                return self._reply(200, page, "text/html")
            if url.path == "/tv":
                return self._reply(200, pages["tv"], "text/html")
            if url.path == "/api/tv":
                return self._json(monitor.tv())
            if url.path == "/api/profiles":
                return self._json({"order": profiles.ORDER,
                                   "profiles": [profiles.public(profiles.get(p))
                                                for p in profiles.ORDER + ["GENERIC"]]})
            if url.path == "/api/oee":
                return self._json(monitor.oee_all())
            if url.path == "/api/backup.db":
                name = f"clipon-backup-{datetime.now(cfg.tz):%Y%m%d-%H%M}.db"
                return self._reply(200, monitor.backup_bytes(), "application/x-sqlite3",
                                   {"Content-Disposition": f'attachment; filename="{name}"'})
            if url.path == "/labels":
                return self._reply(200, self._labels_page(), "text/html")
            qm = re.fullmatch(r"/qr/([A-Za-z0-9_-]{1,32})\.svg", url.path)
            if qm:
                return self._reply(200, qr.to_svg(self._mobile_url(qm.group(1))), "image/svg+xml")
            if url.path == "/api/fleet":
                return self._json(monitor.fleet())
            if url.path == "/api/events":
                return self._json(monitor.events(days))
            if url.path == "/api/starts":
                return self._json(monitor.starts(days, device=q.get("device", [None])[0]))
            if url.path == "/api/pareto":
                return self._json(monitor.pareto(days))
            if url.path == "/api/export.csv":
                kind = q.get("kind", ["readings"])[0]
                if kind not in ("readings", "events"):
                    return self._reply(400, "bad kind")
                name = f"clipon-{kind}-{datetime.now(cfg.tz):%Y%m%d}.csv"
                return self._reply(200, monitor.export_csv(kind, days), "text/csv",
                                   {"Content-Disposition": f'attachment; filename="{name}"'})
            if url.path == "/api/digest":
                dev_list = [r["device"] for r in monitor.fleet()["machines"]]
                now = time.time()
                return self._reply(200, monitor.digest_text(dev_list, monitor._midnight(now), now))
            self._reply(404)

        def do_POST(self):
            path = urllib.parse.urlsplit(self.path).path
            if path == "/api/telemetry":
                try:
                    raw = self._raw_body(3072)
                except ValueError as ex:
                    return self._reply(400, str(ex))
                if not self._device_ok(raw):
                    return self._reply(401)
                try:
                    monitor.ingest(json.loads(raw))
                except ValueError as ex:  # includes bad JSON
                    return self._reply(400, str(ex))
                return self._reply(200, "ok")
            if path == "/api/whatsapp":
                return self._whatsapp_inbound()
            mt = re.fullmatch(r"/api/m/([A-Za-z0-9_-]{1,32})/tag", path)
            if mt:   # the operator's phone: authorised by the machine's own link token
                try:
                    body = self._body(512)
                    if not monitor.mobile_ok(mt.group(1), body.get("t")):
                        return self._reply(403, "bad link")
                    if body.get("reason") not in REASONS:
                        return self._reply(400, "bad reason")
                    return self._json({"ok": True, "event": monitor.mobile_tag(mt.group(1), body["reason"])})
                except KeyError:
                    return self._reply(404, "nothing to tag yet")
                except (ValueError, TypeError, AttributeError):
                    return self._reply(400, "bad request")
            if not self._logged_in():
                return self._reply(401, extra={"WWW-Authenticate": 'Basic realm="monitor"'})
            # A custom header cannot be sent cross-site without CORS, which we never allow.
            if self.headers.get("X-Requested-With") != "dashboard":
                return self._reply(403, "missing X-Requested-With")
            m = re.fullmatch(r"/api/(machines|events)/([A-Za-z0-9_-]{1,32})/(command|snooze|tag|profile)", path)
            if not m:
                return self._reply(404)
            kind, ident, action = m.groups()
            try:
                body = self._body()
                if kind == "machines" and action == "command":
                    monitor.set_command(ident, body.get("cmd"))
                elif kind == "machines" and action == "profile":
                    monitor.set_profile(ident, body.get("profile"))
                elif kind == "machines" and action == "snooze":
                    monitor.snooze(ident, float(body.get("minutes", 0)))
                elif kind == "events" and action == "tag":
                    monitor.tag(int(ident), body.get("reason"))
                else:
                    return self._reply(404)
            except KeyError:
                return self._reply(404, "not found")
            except (ValueError, TypeError, AttributeError) as ex:
                return self._reply(400, str(ex))
            self._json({"ok": True})

        def _mobile_url(self, dev):
            base = cfg.base_url or "http://" + (self.headers.get("Host") or f"localhost:{cfg.port}")
            return f"{base}/m/{dev}?t={monitor.mobile_token(dev)}"

        def _labels_page(self):
            cards = "".join(
                f'<figure><img alt="QR code for {html.escape(m["name"])}" src="/qr/{m["device"]}.svg">'
                f'<figcaption><b>{html.escape(m["name"])}</b><br>Scan to say why it stopped</figcaption></figure>'
                for m in monitor.fleet()["machines"])
            return ('<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">'
                    '<title>Machine labels</title><style>body{font:16px system-ui;margin:24px}'
                    'section{display:flex;flex-wrap:wrap;gap:24px}figure{margin:0;width:220px;text-align:center;'
                    'border:1px solid #999;padding:12px;break-inside:avoid}img{width:200px;height:200px}'
                    '@media print{p{display:none}}</style><p>Print this page and stick each label on its machine.</p>'
                    f'<section>{cards}</section>')

        def _whatsapp_verify(self, q):
            e = cfg.env
            if (q.get("hub.mode", [""])[0] == "subscribe" and e.get("WA_VERIFY_TOKEN")
                    and hmac.compare_digest(q.get("hub.verify_token", [""])[0].encode(),
                                            e["WA_VERIFY_TOKEN"].encode())):
                return self._reply(200, q.get("hub.challenge", [""])[0])
            return self._reply(403)

        def _whatsapp_inbound(self):
            e = cfg.env
            try:
                raw = self._raw_body(65536)
            except ValueError:
                return self._reply(400)
            if not chat.whatsapp_signature_ok(e.get("WA_APP_SECRET", ""), raw,
                                              self.headers.get("X-Hub-Signature-256", "")):
                return self._reply(403)
            try:
                payload = json.loads(raw)
            except ValueError:
                return self._reply(400)
            allowed = [n for k in ("WA_TO", "WA_TO_SUPERVISOR", "WA_TO_MANAGER")
                       for n in e.get(k, "").split(",") if n.strip()]
            for sender, text in chat.whatsapp_messages(payload, allowed):
                answer = monitor.bot.handle(text)
                if answer and e.get("WA_ACCESS_TOKEN") and e.get("WA_PHONE_NUMBER_ID"):
                    url = (f"https://graph.facebook.com/{e.get('WA_API_VERSION', 'v26.0')}/"
                           f"{e['WA_PHONE_NUMBER_ID']}/messages")
                    body = chat.whatsapp_reply_payload(e["WA_PHONE_NUMBER_ID"], sender, answer)
                    threading.Thread(target=self._wa_send, args=(url, body), daemon=True).start()
            self._reply(200, "ok")   # Meta retries anything that is not a 200

        def _wa_send(self, url, body):
            try:
                monitor.notifier._post(url, body, {"Authorization": f"Bearer {cfg.env['WA_ACCESS_TOKEN']}"})
            except Exception as ex:
                print("WhatsApp reply failed:", type(ex).__name__, flush=True)

        def log_message(self, *args):
            pass

    return Handler


def main():
    load_dotenv()
    cfg = Config()
    if len(cfg.api_key) < 16 or len(cfg.password) < 8:
        raise SystemExit("Set API_KEY (16+ characters) and DASHBOARD_PASSWORD (8+) "
                         "in server/.env. See .env.example.")
    monitor = Monitor(cfg, Notifier(cfg.env))

    def scheduler():
        n = 0
        while True:
            time.sleep(30)
            n += 1
            try:
                monitor.check_offline()
                monitor.check_peak_demand()
                if n % 2 == 0:
                    monitor.send_digests()
                if n % 20 == 0:
                    monitor.check_wear()
            except Exception as ex:  # keep the scheduler alive
                print("scheduler error:", type(ex).__name__, ex, flush=True)

    threading.Thread(target=scheduler, daemon=True).start()
    if cfg.env.get("MDNS", "1") not in ("0", "false", "no"):
        r = mdns.start(cfg.env.get("MDNS_HOST", "clipon-server"), cfg.port, cfg.env.get("MDNS_IP") or None)
        if r:
            print(f"Announcing _clipon._tcp as {r.host}.local ({r.ip}:{r.port}) so monitors set to "
                  "'server auto' find this server.", flush=True)
    if chat.TelegramPoller(monitor.bot, cfg.env).start():
        print("Telegram commands on: /status /today /cost, and replies to alerts.", flush=True)
    print(f"Dashboard on http://{cfg.host}:{cfg.port}/", flush=True)
    ThreadingHTTPServer((cfg.host, cfg.port), make_handler(monitor)).serve_forever()


if __name__ == "__main__":
    main()
