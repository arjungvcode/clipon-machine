#!/usr/bin/env python3
"""Telemetry server, fleet dashboard and alerts for the clip-on machine monitor.

Python 3.9+ standard library only (CLAUDE.md). Run:  python3 app.py
Settings: environment variables or server/.env. Machines, shifts, breaks and
hourly costs: server/factory.json (see factory.example.json).
"""
import base64
import csv
import hmac
import io
import json
import math
import os
import re
import sqlite3
import statistics
import threading
import time
import urllib.parse
import urllib.request
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from zoneinfo import ZoneInfo

HERE = os.path.dirname(os.path.abspath(__file__))
DAY_NAMES = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]
DEVICE_RE = re.compile(r"[A-Za-z0-9_-]{1,32}")
# Keep in step with firmware/monitor/monitor_core.h and sim/virtual_factory.py.
# OFFLINE is never sent: the server decides it from missing heartbeats.
STATES = ("OFF", "IDLE", "ACTIVE", "FAULT", "DETACHED")
REQUIRED = ("off_s", "idle_s", "active_s", "fault_s", "idle_wh", "active_wh",
            "amps", "vib_mg", "peak_hz", "age_s", "boot", "seq")
OPTIONAL = ("detached_s", "active_amps", "active_mg", "queued")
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
    def __init__(self, device, name, cost_per_hour, shifts):
        self.device, self.name, self.cost_per_hour, self.shifts = device, name, cost_per_hour, shifts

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
        self.machines = {}
        for dev, m in factory.get("machines", {}).items():
            if not DEVICE_RE.fullmatch(dev):
                raise ValueError("bad machine id in factory.json: " + dev)
            self.machines[dev] = self._machine(dev, m)

    def _machine(self, dev, m):
        shifts = [Shift(s.get("name", "Shift"), s["start"], s["end"], s.get("days", DAY_NAMES),
                        s.get("breaks", ())) for s in m.get("shifts", self.default["shifts"])]
        return Machine(dev, m.get("name", dev),
                       float(m.get("cost_per_hour", self.default["cost_per_hour"])), shifts)

    def machine(self, dev):
        if dev not in self.machines:
            self.machines[dev] = self._machine(dev, {})
        return self.machines[dev]


# ---------- alerts ----------

class Notifier:
    """Sends to every channel that is configured; always logs."""

    def __init__(self, env):
        self.env = env

    def send(self, text):
        print("ALERT:", text, flush=True)
        threading.Thread(target=self._deliver, args=(text,), daemon=True).start()

    def _post(self, url, payload, headers=None):
        req = urllib.request.Request(
            url, json.dumps(payload).encode(),
            {"Content-Type": "application/json", **(headers or {})})
        with urllib.request.urlopen(req, timeout=15) as res:
            res.read()

    def _deliver(self, text):
        e = self.env
        if e.get("TELEGRAM_BOT_TOKEN") and e.get("TELEGRAM_CHAT_ID"):
            try:
                self._post(
                    f"https://api.telegram.org/bot{e['TELEGRAM_BOT_TOKEN']}/sendMessage",
                    {"chat_id": e["TELEGRAM_CHAT_ID"], "text": text})
            except Exception as ex:  # never print the URL: it holds the token
                print("Telegram send failed:", type(ex).__name__, flush=True)
        if e.get("WA_ACCESS_TOKEN") and e.get("WA_PHONE_NUMBER_ID"):
            version = e.get("WA_API_VERSION", "v26.0")
            url = f"https://graph.facebook.com/{version}/{e['WA_PHONE_NUMBER_ID']}/messages"
            for number in filter(None, e.get("WA_TO", "").split(",")):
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
    if data.get("state") not in STATES:
        raise ValueError("bad state")
    rec["state"] = data["state"]
    rec["anomaly"] = 1 if data.get("anomaly") is True else 0
    for key, limit in (("fw", 16), ("cal", 96)):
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
"""
# Columns added after the first release: (table, column, type)
MIGRATIONS = [
    ("readings", "detached_s", "REAL DEFAULT 0"), ("readings", "active_amps", "REAL DEFAULT 0"),
    ("readings", "active_mg", "REAL DEFAULT 0"), ("readings", "rssi", "INTEGER DEFAULT 0"),
    ("status", "detach_alert_ts", "REAL DEFAULT 0"), ("status", "wear_alert_ts", "REAL DEFAULT 0"),
    ("status", "wear", "TEXT DEFAULT ''"), ("status", "snooze_until", "REAL DEFAULT 0"),
    ("status", "pending_cmd", "TEXT DEFAULT ''"), ("status", "cal", "TEXT DEFAULT ''"),
    ("status", "fw", "TEXT DEFAULT ''"), ("status", "queued", "INTEGER DEFAULT 0"),
]


class Monitor:
    def __init__(self, cfg, notifier):
        self.cfg = cfg
        self.notifier = notifier
        self.lock = threading.RLock()
        self.db = sqlite3.connect(cfg.db_path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript(SCHEMA)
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
                "active_mg,rssi) VALUES (:device,:boot,:seq,:ts,:off_s,:idle_s,:active_s,:fault_s,"
                ":idle_wh,:active_wh,:amps,:vib_mg,:peak_hz,:state,:anomaly,:detached_s,"
                ":active_amps,:active_mg,:rssi)", {**rec, "ts": ts})
            self.db.execute("INSERT OR IGNORE INTO status(device,last_seen,last_ts) "
                            "VALUES (?,?,0)", (dev, now))
            st = self.db.execute("SELECT * FROM status WHERE device=?", (dev,)).fetchone()
            self.db.execute("UPDATE status SET last_seen=?, offline_alerted=0, cal=?, fw=?, "
                            "queued=? WHERE device=?",
                            (now, rec["cal"], rec["fw"], int(rec["queued"]), dev))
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
        if idle and paid:
            if ev is None:
                cur = self.db.execute("INSERT INTO events(device,start_ts,end_ts,seconds) "
                                      "VALUES (?,?,?,0)", (dev, ts - rec["idle_s"], ts))
                ev = self.db.execute("SELECT * FROM events WHERE id=?", (cur.lastrowid,)).fetchone()
            seconds = ev["seconds"] + rec["idle_s"]
            alert = (seconds >= cfg.idle_alert_s and not ev["alerted"] and fresh
                     and not ev["reason"] and now >= st["snooze_until"])
            if alert:
                self.notifier.send(
                    f"{m.name}: idle for {int(seconds // 60)} min during the shift "
                    f"({rec['amps']:.1f} A, about {cfg.currency}"
                    f"{seconds / 3600 * m.cost_per_hour:.0f} so far). Tag a reason on the dashboard "
                    "to silence this.")
            self.db.execute("UPDATE events SET seconds=?, end_ts=?, alerted=? WHERE id=?",
                            (seconds, ts, 1 if alert else ev["alerted"], ev["id"]))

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
        self.db.execute(
            "UPDATE status SET last_ts=?, anomaly_alert_ts=?, fault_alert_ts=?, "
            "detach_alert_ts=? WHERE device=?", (ts, anomaly_ts, fault_ts, detach_ts, dev))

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
        t = {"active": 0.0, "idle": 0.0, "off": 0.0, "fault": 0.0, "idle_kwh": 0.0, "paid": 0.0}
        for r in rows:
            if not m.paid(r["ts"] - 1, self.cfg.tz):
                continue
            t["active"] += r["active_s"]
            t["idle"] += r["idle_s"]
            t["off"] += r["off_s"]
            t["fault"] += r["fault_s"] + (r["detached_s"] or 0)
            t["idle_kwh"] += r["idle_wh"] / 1000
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
        if cmd not in COMMANDS:
            raise ValueError("bad command")
        with self.lock, self.db:
            if not self.db.execute("UPDATE status SET pending_cmd=? WHERE device=?",
                                   (cmd, dev)).rowcount:
                raise KeyError(dev)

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
                out.append({
                    "device": dev, "name": m.name,
                    "state": (last["state"] if last else "OFF") if online else "OFFLINE",
                    "last_seen_s": round(now - st["last_seen"]) if st else None,
                    "amps": last["amps"] if last else 0, "vib_mg": last["vib_mg"] if last else 0,
                    "peak_hz": last["peak_hz"] if last else 0, "rssi": last["rssi"] if last else 0,
                    "anomaly": bool(last and last["anomaly"]),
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
                        "active_amps", "active_mg", "rssi", "anomaly"]
                w.writerow(["time"] + cols)
                for r in self.db.execute(f"SELECT {','.join(cols)} FROM readings WHERE ts>? "
                                         "ORDER BY ts", (now - days * 86400,)):
                    w.writerow([datetime.fromtimestamp(r["ts"], tz).isoformat()] + list(r))
        return buf.getvalue()


# ---------- HTTP ----------

def make_handler(monitor):
    cfg = monitor.cfg
    page = open(os.path.join(HERE, "dashboard.html"), "rb").read()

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

        def _device_key_ok(self):
            key = self.headers.get("X-Api-Key", "")
            return bool(cfg.api_key) and hmac.compare_digest(key.encode(), cfg.api_key.encode())

        def _body(self, limit=4096):
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= limit:
                raise ValueError("bad length")
            return json.loads(self.rfile.read(length))

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            q = urllib.parse.parse_qs(url.query)
            if url.path == "/api/command":  # polled by devices
                if not self._device_key_ok():
                    return self._reply(401)
                dev = q.get("device", [""])[0]
                if not DEVICE_RE.fullmatch(dev):
                    return self._reply(400, "bad device")
                return self._json({"cmd": monitor.take_command(dev)})
            if not self._logged_in():
                return self._reply(401, extra={"WWW-Authenticate": 'Basic realm="monitor"'})
            try:
                days = min(max(float(q.get("days", ["1"])[0]), 0.01), 366)
            except ValueError:
                return self._reply(400, "bad days")
            if url.path == "/":
                return self._reply(200, page, "text/html")
            if url.path == "/api/fleet":
                return self._json(monitor.fleet())
            if url.path == "/api/events":
                return self._json(monitor.events(days))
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
                if not self._device_key_ok():
                    return self._reply(401)
                try:
                    monitor.ingest(self._body(2048))
                except ValueError as ex:
                    return self._reply(400, str(ex))
                return self._reply(200, "ok")
            if not self._logged_in():
                return self._reply(401, extra={"WWW-Authenticate": 'Basic realm="monitor"'})
            # A custom header cannot be sent cross-site without CORS, which we never allow.
            if self.headers.get("X-Requested-With") != "dashboard":
                return self._reply(403, "missing X-Requested-With")
            m = re.fullmatch(r"/api/(machines|events)/([A-Za-z0-9_-]{1,32})/(command|snooze|tag)", path)
            if not m:
                return self._reply(404)
            kind, ident, action = m.groups()
            try:
                body = self._body()
                if kind == "machines" and action == "command":
                    monitor.set_command(ident, body.get("cmd"))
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
                if n % 2 == 0:
                    monitor.send_digests()
                if n % 20 == 0:
                    monitor.check_wear()
            except Exception as ex:  # keep the scheduler alive
                print("scheduler error:", type(ex).__name__, ex, flush=True)

    threading.Thread(target=scheduler, daemon=True).start()
    print(f"Dashboard on http://{cfg.host}:{cfg.port}/", flush=True)
    ThreadingHTTPServer((cfg.host, cfg.port), make_handler(monitor)).serve_forever()


if __name__ == "__main__":
    main()
