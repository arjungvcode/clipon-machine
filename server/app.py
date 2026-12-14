#!/usr/bin/env python3
"""Telemetry server, dashboard and alerts for the clip-on machine monitor.

Python 3.9+ standard library only. Run:  python3 app.py
Settings come from environment variables or a .env file beside this script.
"""
import base64
import hmac
import html
import json
import math
import os
import re
import sqlite3
import threading
import time
import urllib.request
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from zoneinfo import ZoneInfo

HERE = os.path.dirname(os.path.abspath(__file__))
DAY_NAMES = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]
DEVICE_RE = re.compile(r"[A-Za-z0-9_-]{1,32}")
STATES = {"OFF", "IDLE", "ACTIVE", "FAULT"}
NUMBERS = ("off_s", "idle_s", "active_s", "fault_s", "idle_wh", "active_wh",
           "amps", "vib_mg", "peak_hz", "age_s", "boot", "seq")


def load_dotenv(path=os.path.join(HERE, ".env")):
    if not os.path.exists(path):
        return
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                key, value = line.split("=", 1)
                os.environ.setdefault(key.strip(), value.strip().strip('"'))


class Config:
    def __init__(self, env=os.environ):
        self.api_key = env.get("API_KEY", "")
        self.password = env.get("DASHBOARD_PASSWORD", "")
        self.db_path = env.get("DB_PATH", os.path.join(HERE, "monitor.db"))
        self.host = env.get("HOST", "0.0.0.0")
        self.port = int(env.get("PORT", "8000"))
        self.tz = ZoneInfo(env.get("TIMEZONE", "Asia/Kolkata"))
        self.shift_start = self._minutes(env.get("SHIFT_START", "09:00"))
        self.shift_end = self._minutes(env.get("SHIFT_END", "18:00"))
        self.shift_days = {d.strip().lower()[:3] for d in
                           env.get("SHIFT_DAYS", "mon,tue,wed,thu,fri,sat").split(",")}
        self.idle_alert_s = float(env.get("IDLE_ALERT_MINUTES", "15")) * 60
        self.offline_s = float(env.get("OFFLINE_ALERT_MINUTES", "5")) * 60
        self.tariff = float(env.get("TARIFF_PER_KWH", "9"))
        self.currency = env.get("CURRENCY", "₹")
        self.env = env

    @staticmethod
    def _minutes(text):
        h, m = text.split(":")
        return int(h) * 60 + int(m)

    def shift_start_of(self, ts):
        """Start time of the shift containing ts, or None outside shifts."""
        now = datetime.fromtimestamp(ts, self.tz)
        minute = now.hour * 60 + now.minute + now.second / 60
        start, end = self.shift_start, self.shift_end
        if start < end:
            inside, day = start <= minute < end, now
        else:  # overnight shift belongs to the day it started
            if minute >= start:
                inside, day = True, now
            else:
                inside, day = minute < end, now - timedelta(days=1)
        if not inside or DAY_NAMES[day.weekday()] not in self.shift_days:
            return None
        return day.replace(hour=start // 60, minute=start % 60,
                           second=0, microsecond=0).timestamp()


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
                            {"type": "text", "text": text}]}],
                    },
                }
                try:
                    self._post(url, body,
                               {"Authorization": f"Bearer {e['WA_ACCESS_TOKEN']}"})
                except Exception as ex:
                    print("WhatsApp send failed:", type(ex).__name__, flush=True)


def validate(data):
    """Return a clean record or raise ValueError."""
    if not isinstance(data, dict):
        raise ValueError("not an object")
    device = data.get("device")
    if not isinstance(device, str) or not DEVICE_RE.fullmatch(device):
        raise ValueError("bad device id")
    rec = {"device": device}
    for key in NUMBERS:
        v = data.get(key)
        if isinstance(v, bool) or not isinstance(v, (int, float)) \
                or not math.isfinite(v) or v < 0 or v > 1e10:
            raise ValueError("bad " + key)
        rec[key] = v
    if data.get("state") not in STATES:
        raise ValueError("bad state")
    rec["state"] = data["state"]
    rec["anomaly"] = 1 if data.get("anomaly") is True else 0
    return rec


class Monitor:
    def __init__(self, cfg, notifier):
        self.cfg = cfg
        self.notifier = notifier
        self.lock = threading.Lock()
        self.db = sqlite3.connect(cfg.db_path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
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
        """)

    def ingest(self, data, now=None):
        rec = validate(data)
        now = time.time() if now is None else now
        ts = now - rec.pop("age_s")
        with self.lock, self.db:
            cur = self.db.execute(
                "INSERT OR IGNORE INTO readings VALUES "
                "(:device,:boot,:seq,:ts,:off_s,:idle_s,:active_s,:fault_s,"
                ":idle_wh,:active_wh,:amps,:vib_mg,:peak_hz,:state,:anomaly)",
                {**rec, "ts": ts})
            dev = rec["device"]
            self.db.execute("INSERT OR IGNORE INTO status(device,last_seen,last_ts) "
                            "VALUES (?,?,0)", (dev, now))
            st = self.db.execute("SELECT * FROM status WHERE device=?", (dev,)).fetchone()
            self.db.execute("UPDATE status SET last_seen=?, offline_alerted=0 "
                            "WHERE device=?", (now, dev))
            if cur.rowcount and ts > st["last_ts"]:  # new and in order
                self._rules(rec, st, ts, now)

    def _rules(self, rec, st, ts, now):
        cfg, dev = self.cfg, rec["device"]
        total = sum(rec[k] for k in ("off_s", "idle_s", "active_s", "fault_s"))
        streak, alerted = st["idle_streak"], st["idle_alerted"]
        shift = cfg.shift_start_of(ts)
        idle = (rec["active_s"] == 0 and rec["state"] == "IDLE"
                and total > 0 and rec["idle_s"] >= 0.8 * total)
        gap = ts - st["last_ts"] > total + 120
        if shift is None or not idle or gap or st["last_ts"] < shift:
            streak, alerted = 0, 0
        if shift is not None and idle:
            streak += min(rec["idle_s"], ts - shift)  # only time inside the shift
        fresh = now - ts < 300  # no alerts for old, back-filled data
        if streak >= cfg.idle_alert_s and not alerted and fresh:
            self.notifier.send(f"{dev}: idle for {int(streak // 60)} min during shift "
                               f"({rec['amps']:.1f} A). Check or switch off.")
            alerted = 1
        anomaly_ts, fault_ts = st["anomaly_alert_ts"], st["fault_alert_ts"]
        if rec["anomaly"] and fresh and now - anomaly_ts > 6 * 3600:
            self.notifier.send(f"{dev}: vibration has risen well above its healthy "
                               "baseline. Inspect bearings, belt and mounting.")
            anomaly_ts = now
        if rec["state"] == "FAULT" and fresh and now - fault_ts > 6 * 3600:
            self.notifier.send(f"{dev}: sensor fault. Check the magnet, cable and CT "
                               "plug. Idle time is not being counted.")
            fault_ts = now
        self.db.execute(
            "UPDATE status SET last_ts=?, idle_streak=?, idle_alerted=?, "
            "anomaly_alert_ts=?, fault_alert_ts=? WHERE device=?",
            (ts, streak, alerted, anomaly_ts, fault_ts, dev))

    def check_offline(self, now=None):
        now = time.time() if now is None else now
        shift = self.cfg.shift_start_of(now)
        if shift is None or now - shift < self.cfg.offline_s:
            return
        with self.lock, self.db:
            rows = self.db.execute(
                "SELECT device FROM status WHERE offline_alerted=0 AND last_seen<?",
                (now - self.cfg.offline_s,)).fetchall()
            for r in rows:
                self.notifier.send(f"{r['device']}: monitor has stopped reporting "
                                   "(power or Wi-Fi).")
                self.db.execute("UPDATE status SET offline_alerted=1 WHERE device=?",
                                (r["device"],))

    def summary(self, now=None):
        now = time.time() if now is None else now
        midnight = datetime.fromtimestamp(now, self.cfg.tz).replace(
            hour=0, minute=0, second=0, microsecond=0).timestamp()
        out = []
        with self.lock:
            devices = self.db.execute("SELECT * FROM status ORDER BY device").fetchall()
            for d in devices:
                t = self.db.execute(
                    "SELECT COALESCE(SUM(active_s),0) a, COALESCE(SUM(idle_s),0) i, "
                    "COALESCE(SUM(off_s),0) o, COALESCE(SUM(idle_wh),0) iwh, "
                    "COALESCE(SUM(active_wh),0) awh FROM readings "
                    "WHERE device=? AND ts>=?", (d["device"], midnight)).fetchone()
                last = self.db.execute(
                    "SELECT * FROM readings WHERE device=? ORDER BY ts DESC LIMIT 1",
                    (d["device"],)).fetchone()
                out.append({
                    "device": d["device"],
                    "online": now - d["last_seen"] < self.cfg.offline_s,
                    "state": last["state"] if last else "?",
                    "amps": last["amps"] if last else 0,
                    "vib_mg": last["vib_mg"] if last else 0,
                    "anomaly": bool(last and last["anomaly"]),
                    "active_h": t["a"] / 3600, "idle_h": t["i"] / 3600,
                    "off_h": t["o"] / 3600, "idle_kwh": t["iwh"] / 1000,
                    "active_kwh": t["awh"] / 1000,
                    "idle_cost": t["iwh"] / 1000 * self.cfg.tariff,
                })
        return out


def render(rows, cfg):
    cells = []
    for r in rows:
        state = r["state"] if r["online"] else "OFFLINE"
        cells.append(
            f"<tr><td>{html.escape(r['device'])}</td>"
            f"<td><span class='s {html.escape(state)}'>{html.escape(state)}</span>"
            f"{' ⚠ vibration' if r['anomaly'] else ''}</td>"
            f"<td>{r['active_h']:.2f}</td><td>{r['idle_h']:.2f}</td>"
            f"<td>{r['idle_kwh']:.2f}</td>"
            f"<td>{html.escape(cfg.currency)}{r['idle_cost']:.0f}</td>"
            f"<td>{r['amps']:.1f}</td><td>{r['vib_mg']:.0f}</td></tr>")
    body = "".join(cells) or "<tr><td colspan=8>No devices have reported yet.</td></tr>"
    return f"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="15"><title>Machine monitor</title><style>
body{{font:15px system-ui,sans-serif;margin:24px;color:#1c2430;background:#fff}}
table{{border-collapse:collapse;width:100%}}
td,th{{padding:8px 10px;border-bottom:1px solid #e3e7ec;text-align:left}}
.wrap{{overflow-x:auto}} .s{{padding:2px 8px;border-radius:4px;background:#e3e7ec}}
.ACTIVE{{background:#cdeccd}} .IDLE{{background:#ffe2a8}}
.FAULT,.OFFLINE{{background:#f6c4c4}}
</style></head><body><h1>Machine monitor: today</h1><div class="wrap"><table>
<tr><th>Machine</th><th>Now</th><th>Working h</th><th>Idle h</th><th>Idle kWh*</th>
<th>Idle cost*</th><th>Amps</th><th>Vibration mg</th></tr>{body}</table></div>
<p>*Estimated from current and the configured voltage and power factor.
Not billing grade.</p></body></html>"""


def make_handler(monitor):
    cfg = monitor.cfg

    class Handler(BaseHTTPRequestHandler):
        timeout = 20

        def _reply(self, code, body=b"", ctype="text/plain", extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _logged_in(self):
            header = self.headers.get("Authorization", "")
            if not header.startswith("Basic "):
                return False
            try:
                _, password = base64.b64decode(header[6:]).decode().split(":", 1)
            except ValueError:
                return False
            return hmac.compare_digest(password.encode(), cfg.password.encode())

        def do_GET(self):
            if self.path not in ("/", "/api/summary"):
                return self._reply(404)
            if not self._logged_in():
                return self._reply(401, extra={
                    "WWW-Authenticate": 'Basic realm="monitor"'})
            rows = monitor.summary()
            if self.path == "/":
                return self._reply(200, render(rows, cfg).encode(), "text/html")
            self._reply(200, json.dumps(rows).encode(), "application/json")

        def do_POST(self):
            if self.path != "/api/telemetry":
                return self._reply(404)
            key = self.headers.get("X-Api-Key", "")
            if not hmac.compare_digest(key.encode(), cfg.api_key.encode()):
                return self._reply(401)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 2048:
                    raise ValueError("bad length")
                monitor.ingest(json.loads(self.rfile.read(length)))
            except ValueError as ex:
                return self._reply(400, str(ex).encode())
            self._reply(200, b"ok")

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

    def watchdog():
        while True:
            time.sleep(30)
            monitor.check_offline()

    threading.Thread(target=watchdog, daemon=True).start()
    print(f"Dashboard on http://{cfg.host}:{cfg.port}/", flush=True)
    ThreadingHTTPServer((cfg.host, cfg.port), make_handler(monitor)).serve_forever()


if __name__ == "__main__":
    main()
