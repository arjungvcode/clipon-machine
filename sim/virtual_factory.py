#!/usr/bin/env python3
"""Virtual factory: simulated clip-on monitors that post to the real server.

Python 3.9+ standard library only. Every simulated machine synthesises a 50 Hz
CT waveform (with motor inrush), vibration (with floor crosstalk from its
neighbours) and a gravity vector, runs the same state rules as the firmware
(ported from firmware/monitor/monitor_core.h), and posts the exact firmware
JSON to /api/telemetry. It also polls /api/command, so the dashboard's
calibration buttons work. Everything here is [SIMULATED].

    cd server && python3 app.py                       # in one terminal
    python3 sim/virtual_factory.py                    # in another

Type "help" for fault injection commands (idle, detach, dropout, wear, ...).
"""
import argparse
import json
import math
import os
import random
import sys
import threading
import time
import urllib.error
import urllib.request

# Keep in step with firmware/monitor/monitor_core.h and server/app.py.
STATES = ("OFF", "IDLE", "ACTIVE", "FAULT", "DETACHED")
FW = "sim-2.1.0"


# ---------- ports of the firmware core (monitor_core.h) ----------

def rms_current(samples_mv, amps_per_volt, noise_amps):
    mean = sum(samples_mv) / len(samples_mv)
    sq = sum((x - mean) ** 2 for x in samples_mv) / len(samples_mv)
    raw = math.sqrt(sq) / 1000 * amps_per_volt
    p = raw * raw - noise_amps * noise_amps
    return mean, math.sqrt(p) if p > 0 else 0.0


class Thresholds:
    def __init__(self, off_amps=0.8, off_exit_amps=0.6, work_mg=150, work_exit_mg=120, work_amps=0):
        self.off_amps, self.off_exit_amps = off_amps, off_exit_amps
        self.work_mg, self.work_exit_mg, self.work_amps = work_mg, work_exit_mg, work_amps


class InrushFilter:
    def __init__(self, settle_ms=3000):
        self.settle_ms, self.since, self.was_on = settle_ms, 0, False

    def update(self, now_ms, amps, on_amps):
        on = amps >= on_amps
        if on and not self.was_on:
            self.since = now_ms
        self.was_on = on
        return on and now_ms - self.since < self.settle_ms


class StateDetector:
    def __init__(self, hold_ms=20000, mismatch_ms=60000):
        self.hold_ms, self.mismatch_ms = hold_ms, mismatch_ms
        self.last_work = self.shake_since = self.shake_last = 0
        self.has_work = self.shaking = self.powered = False

    def update(self, now, amps, vib, ok, t, current_trusted=True):
        if not ok:
            self.has_work = self.shaking = self.powered = False
            return "FAULT"
        self.powered = amps >= (t.off_exit_amps if self.powered else t.off_amps)
        if not self.powered:
            self.has_work = False
            if t.work_mg > 0 and vib >= t.work_mg:
                if not self.shaking:
                    self.shake_since = now
                self.shaking, self.shake_last = True, now
            elif self.shaking and now - self.shake_last > self.hold_ms:
                self.shaking = False
            return "FAULT" if self.shaking and now - self.shake_since >= self.mismatch_ms else "OFF"
        self.shaking = False
        needed = t.work_exit_mg if self.has_work else t.work_mg
        current_ok = t.work_amps <= 0 or not current_trusted or amps >= t.work_amps
        if vib >= needed and current_ok:
            self.has_work, self.last_work = True, now
        if self.has_work and now - self.last_work <= self.hold_ms:
            return "ACTIVE"
        self.has_work = False
        return "IDLE"


def angle_deg(a, b):
    na, nb = math.sqrt(sum(x * x for x in a)), math.sqrt(sum(x * x for x in b))
    if na < 1 or nb < 1:
        return 180.0
    c = max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b)) / (na * nb)))
    return math.degrees(math.acos(c))


class DetachDetector:
    def __init__(self, limit=25, release=20, alpha=0.3, need=3):
        self.limit, self.release, self.alpha, self.need = limit, release, alpha, need
        self.filt, self.count, self.detached = None, 0, False

    def update(self, g, mounted):
        if self.filt is None:
            self.filt = list(g)
        else:
            self.filt = [f + self.alpha * (x - f) for f, x in zip(self.filt, g)]
        mag = math.sqrt(sum(x * x for x in self.filt))
        ang = angle_deg(self.filt, mounted)
        if not 600 < mag < 1400 or ang > self.limit:
            self.count = min(self.count + 1, self.need)
        elif ang < self.release and self.count > 0:
            self.count -= 1
        if self.count >= self.need:
            self.detached = True
        if self.count == 0:
            self.detached = False
        return self.detached


def compute_thresholds(off, idle, active):
    """Port of computeThresholds(). Each arg: (amps, mg). Returns (Thresholds, message)."""
    gap = idle[0] - off[0]
    if gap < 0.3 or idle[0] < off[0] * 2:
        return None, "idle current is too close to off current"
    t = Thresholds(off[0] + 0.4 * gap, off[0] + 0.25 * gap)
    idle_mg = max(idle[1], 1)
    if active[1] >= idle_mg * 1.3 and active[1] - idle[1] >= 15:
        t.work_mg = math.sqrt(idle_mg * active[1])
        t.work_exit_mg = idle[1] + 0.6 * (t.work_mg - idle[1])
        return t, f"saved: on {t.off_amps:.2f} A, work {t.work_mg:.0f} mg"
    if active[0] >= idle[0] * 1.15 and active[0] - idle[0] >= 0.3:
        t.work_mg = t.work_exit_mg = 0
        t.work_amps = idle[0] + 0.5 * (active[0] - idle[0])
        return t, f"saved: on {t.off_amps:.2f} A, work {t.work_amps:.1f} A (using current)"
    return None, "idle and working look the same on both sensors"


# ---------- machines ----------

PROFILES = {
    # idle A, work A, idle mg, work mg, mean work min, mean idle min, stroke period s
    "lathe": (3.5, 6.5, 28, 240, 6, 2, 0),
    "press": (5.0, 9.0, 40, 420, 4, 2, 4),
    "cnc": (6.0, 11.0, 55, 160, 12, 3, 0),
    "drill": (1.8, 3.2, 20, 190, 3, 4, 0),
}


class Machine:
    def __init__(self, factory, device, profile, rng):
        self.f, self.device, self.rng = factory, device, rng
        (self.idle_a, self.work_a, self.idle_mg, self.work_mg, self.work_min,
         self.idle_min, self.stroke_s) = PROFILES[profile]
        self.mode, self.mode_until = "idle", 0.0
        self.forced = None             # (mode, until) set by a CLI command
        self.detached = self.ct_unplugged = False
        self.wear = 1.0                # multiplies working vibration and current
        self.spike = False             # bearing fault: raises idle vibration
        self.dropout_until = 0.0
        self.mounted = [rng.uniform(-80, 80), rng.uniform(-80, 80), 995.0]
        self.th = Thresholds(off_amps=0.4 * self.idle_a, off_exit_amps=0.25 * self.idle_a,
                             work_mg=math.sqrt(self.idle_mg * self.work_mg),
                             work_exit_mg=self.idle_mg + 0.6 * (math.sqrt(self.idle_mg * self.work_mg) - self.idle_mg))
        self.det, self.inrush, self.detach = StateDetector(), InrushFilter(), DetachDetector()
        self.anomaly_count, self.anomaly = 0, False
        self.prev_on, self.on_since = False, 0.0
        self.boot, self.seq = rng.randrange(1, 2 ** 31), 0
        self.acc = self._blank()
        self.outbox = []
        self.state, self.amps, self.vib = "OFF", 0.0, 0.0
        self.cal_msg, self.cal_step, self.cal_until, self.cal_data, self.cal_samples = "calibrated", None, 0, {}, []
        self.lock = threading.Lock()

    @staticmethod
    def _blank():
        return {k: 0.0 for k in ("off_s", "idle_s", "active_s", "fault_s", "detached_s",
                                 "idle_wh", "active_wh")} | {"a_sum": 0.0, "mg_sum": 0.0, "n": 0}

    def _pick_mode(self, now):
        if self.forced and now < self.forced[1]:
            return self.forced[0]
        self.forced = None
        if self.f.lunch_until > now:
            return "off" if self.device.startswith("drill") else "idle"
        if now >= self.mode_until:
            r = self.rng.random()
            if self.mode == "work":
                self.mode = "off" if r < 0.08 else "idle"
            else:
                self.mode = "work" if r < 0.85 else "off"
            mean = {"work": self.work_min, "idle": self.idle_min, "off": 3}[self.mode]
            self.mode_until = now + 60 * self.rng.expovariate(1 / mean)
        return self.mode

    def tick(self, now, neighbour_mg):
        mode = self._pick_mode(now)
        on = mode != "off"
        if on and not self.prev_on:
            self.on_since = now
        self.prev_on = on
        # current: 50 Hz, 4 kHz, 200 ms, with motor inrush after switch-on
        i_rms = 0.0
        if on:
            i_rms = (self.work_a * self.wear if mode == "work" else self.idle_a) * self.rng.uniform(0.95, 1.05)
            since = now - self.on_since
            if since < 2.5:
                i_rms *= 1 + 5 * math.exp(-since / 0.7)
        apv = 2000 / 47  # SCT-013-000 with the 47 ohm burden
        peak_mv = 0 if self.ct_unplugged else i_rms / apv * 1000 * math.sqrt(2)
        samples = [1650 + peak_mv * math.sin(2 * math.pi * 50 * k / 4000) + self.rng.gauss(0, 3)
                   for k in range(800)]
        bias, amps = rms_current(samples, apv, 0.15)
        # vibration
        if mode == "work":
            vib = self.work_mg * self.wear
            if self.stroke_s:  # press: bursts on each stroke
                vib *= 1.0 if (now % self.stroke_s) < 1.2 else 0.15
        elif mode == "idle":
            vib = self.idle_mg * (2.5 if self.spike else 1.0)
        else:
            vib = 4
        vib = math.hypot(vib * self.rng.uniform(0.85, 1.15), 0.15 * neighbour_mg)  # floor crosstalk
        g = list(self.mounted)
        if self.detached:  # hanging on its cable
            g = [self.rng.uniform(-200, 200), 650 + self.rng.uniform(-80, 80), 300 + self.rng.uniform(-80, 80)]
        now_ms = int(now * 1000)
        settling = self.inrush.update(now_ms, amps, self.th.off_amps)
        detached = self.detach.update(g, self.mounted)
        if detached:
            state = "DETACHED"
            self.det = StateDetector()
        else:
            state = self.det.update(now_ms, amps, vib, True, self.th, not settling)
        if state == "IDLE" and not settling:  # anomaly: idle vibration vs baseline
            bad = vib > 2 * self.idle_mg and vib - self.idle_mg > 10
            self.anomaly_count = min(self.anomaly_count + 1, 30) if bad else max(self.anomaly_count - 1, 0)
            self.anomaly = self.anomaly_count >= 30 or (self.anomaly and self.anomaly_count > 0)
        self._calibration(now, state, settling, amps, vib)
        with self.lock:
            dt = self.f.tick_s
            self.state, self.amps, self.vib = state, amps, vib
            a = self.acc
            if state == "IDLE":
                a["idle_s"] += dt
                a["idle_wh"] += 1.732 * 415 * amps * 0.25 * dt / 3600
            elif state == "ACTIVE":
                a["active_s"] += dt
                a["active_wh"] += 1.732 * 415 * amps * 0.75 * dt / 3600
                if not settling:
                    a["a_sum"] += amps
                    a["mg_sum"] += vib
                    a["n"] += 1
            elif state == "OFF":
                a["off_s"] += dt
            elif state == "DETACHED":
                a["detached_s"] += dt
            else:
                a["fault_s"] += dt
        return vib

    def _calibration(self, now, state, settling, amps, vib):
        if not self.cal_step:
            return
        if not settling:
            self.cal_samples.append((amps, vib))
        if now >= self.cal_until:
            step, samples = self.cal_step, self.cal_samples
            self.cal_step = None
            if len(samples) < 8:
                self.cal_msg = "step failed: too few good readings"
                return
            mean = (sum(s[0] for s in samples) / len(samples), sum(s[1] for s in samples) / len(samples))
            self.cal_data[step] = mean
            self.cal_msg = f"{step} done: {mean[0]:.2f} A, {mean[1]:.0f} mg"
            if len(self.cal_data) == 3:
                t, msg = compute_thresholds(self.cal_data["OFF"], self.cal_data["IDLE"], self.cal_data["ACTIVE"])
                if t:
                    self.th = t
                self.cal_msg, self.cal_data = msg, {}

    def command(self, cmd, now):
        steps = {"cal_off": ("OFF", "off"), "cal_idle": ("IDLE", "idle"), "cal_active": ("ACTIVE", "work")}
        if cmd in steps:
            step, mode = steps[cmd]
            self.cal_step, self.cal_until, self.cal_samples = step, now + 20, []
            self.forced = (mode, now + 22)  # the simulated operator obliges
            self.cal_msg = f"recording {step} for 20 s"
        elif cmd == "cal_abort":
            self.cal_step, self.cal_msg = None, "stopped"
        elif cmd == "cal_clear":
            self.cal_data, self.cal_msg = {}, "cleared: not calibrated"

    def report(self, now):
        with self.lock:
            a, self.acc = self.acc, self._blank()
            self.seq += 1
            rec = {"v": 2, "device": self.device, "boot": self.boot, "seq": self.seq,
                   "off_s": round(a["off_s"], 1), "idle_s": round(a["idle_s"], 1),
                   "active_s": round(a["active_s"], 1), "fault_s": round(a["fault_s"], 1),
                   "detached_s": round(a["detached_s"], 1), "idle_wh": round(a["idle_wh"], 3),
                   "active_wh": round(a["active_wh"], 3), "amps": round(self.amps, 2),
                   "vib_mg": round(self.vib, 1), "peak_hz": 24.5,
                   "active_amps": round(a["a_sum"] / a["n"], 2) if a["n"] else 0,
                   "active_mg": round(a["mg_sum"] / a["n"], 1) if a["n"] else 0,
                   "state": self.state, "anomaly": self.anomaly,
                   "rssi": -55 - self.rng.randrange(20), "fw": FW, "cal": self.cal_msg}
            self.outbox.append((now, rec))
            del self.outbox[:-1440]  # same bound as the firmware's RAM buffer


class Factory:
    def __init__(self, args):
        self.args = args
        self.tick_s = 1.0
        self.lunch_until = 0.0
        self.stop = threading.Event()
        rng = random.Random(args.seed)
        names = [("lathe-01", "lathe"), ("press-02", "press"), ("cnc-03", "cnc"), ("drill-04", "drill"),
                 ("lathe-05", "lathe")][:args.machines]
        self.machines = {d: Machine(self, d, p, random.Random(rng.random())) for d, p in names}
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.posted = self.failed = 0

    def http(self, path, body=None):
        req = urllib.request.Request(self.args.server.rstrip("/") + path,
                                     json.dumps(body).encode() if body is not None else None,
                                     {"X-Api-Key": self.args.api_key, "Content-Type": "application/json"})
        with self.opener.open(req, timeout=5) as r:
            return r.status, r.read()

    def run(self):
        next_report = time.time() + self.args.report
        next_poll = time.time() + 2
        while not self.stop.is_set():
            now = time.time()
            vibs = {d: m.vib for d, m in self.machines.items()}
            for d, m in self.machines.items():
                m.tick(now, max([v for k, v in vibs.items() if k != d] or [0]))
            if now >= next_report:
                next_report += self.args.report
                for m in self.machines.values():
                    m.report(now)
            self.flush(now)
            if now >= next_poll:
                next_poll = now + 5
                self.poll(now)
            self.stop.wait(max(0.0, self.tick_s - (time.time() - now)))

    def flush(self, now):
        for m in self.machines.values():
            if now < m.dropout_until:
                continue  # Wi-Fi down: keep buffering, like the firmware
            while m.outbox:
                made, rec = m.outbox[0]
                try:
                    code, _ = self.http("/api/telemetry", {**rec, "age_s": int(now - made)})
                except urllib.error.HTTPError as e:
                    code = e.code
                except OSError:
                    self.failed += 1
                    break
                if code in (200, 400):  # 400 never succeeds: drop it, as the firmware does
                    m.outbox.pop(0)
                    self.posted += code == 200
                if code != 200:
                    self.failed += 1
                    if code == 401:
                        print("Server rejected the API key: use the API_KEY from server/.env", flush=True)
                        self.stop.set()
                    break

    def poll(self, now):
        for m in self.machines.values():
            if now < m.dropout_until:
                continue
            try:
                _, body = self.http(f"/api/command?device={m.device}")
                cmd = json.loads(body).get("cmd")
            except (OSError, ValueError):
                continue
            if cmd:
                print(f"[{m.device}] server command: {cmd}", flush=True)
                m.command(cmd, now)


HELP = """Commands (machine = full id like lathe-01, or a prefix like lathe):
  status                       states, amps, vibration, buffered records
  idle|run|off <m> [min]       force a mode (default 20 min)
  auto <m>                     back to its normal random cycle
  lunch [min]                  everyone stops for lunch (default 30)
  detach <m> / attach <m>      magnet falls off / refitted
  unplug <m> / plug <m>        CT unplugged (vibration with no current -> FAULT)
  dropout <m> [s]              Wi-Fi outage (default 120 s), then back-fill
  wear <m> [pct]               working vibration and current up by pct (default 35)
  spike <m> / heal <m>         bearing fault: idle vibration x2.5 (anomaly)
  cal <m> off|idle|active      run a calibration step locally
  quit"""


def find(factory, name):
    hits = [m for d, m in factory.machines.items() if d == name or d.startswith(name)]
    if len(hits) != 1:
        raise ValueError(f"no single machine matches {name!r}: {', '.join(factory.machines)}")
    return hits[0]


def handle(factory, line):
    parts = line.split()
    if not parts:
        return
    cmd, args, now = parts[0].lower(), parts[1:], time.time()
    if cmd == "help":
        print(HELP)
    elif cmd == "status":
        for m in factory.machines.values():
            extra = " DROPOUT" if now < m.dropout_until else ""
            print(f"  {m.device:9} {m.state:9} {m.amps:6.2f} A {m.vib:6.0f} mg  "
                  f"buffered {len(m.outbox):3}  cal: {m.cal_msg}{extra}")
        print(f"  posted {factory.posted}, failed {factory.failed}")
    elif cmd == "lunch":
        factory.lunch_until = now + 60 * float(args[0] if args else 30)
        print("Lunch break started.")
    elif cmd == "quit":
        factory.stop.set()
    else:
        if not args:
            raise ValueError("which machine?")
        m = find(factory, args[0])
        val = args[1] if len(args) > 1 else None
        if cmd in ("idle", "run", "off"):
            m.forced = ({"run": "work"}.get(cmd, cmd), now + 60 * float(val or 20))
        elif cmd == "auto":
            m.forced = None
        elif cmd in ("detach", "attach"):
            m.detached = cmd == "detach"
        elif cmd in ("unplug", "plug"):
            m.ct_unplugged = cmd == "unplug"
        elif cmd == "dropout":
            m.dropout_until = now + float(val or 120)
        elif cmd == "wear":
            m.wear = 1 + float(val or 35) / 100
        elif cmd in ("spike", "heal"):
            m.spike = cmd == "spike"
        elif cmd == "cal":
            m.command("cal_" + (val or ""), now)
        else:
            raise ValueError("unknown command; type help")
        print(f"[{m.device}] {line}")


def read_key(path):
    if not os.path.exists(path):
        return ""
    for line in open(path, encoding="utf-8"):
        if line.startswith("API_KEY="):
            return line.split("=", 1)[1].strip().strip('"')
    return ""


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--server", default="http://127.0.0.1:8000")
    ap.add_argument("--api-key", default=os.environ.get("API_KEY") or
                    read_key(os.path.join(here, "..", "server", ".env")))
    ap.add_argument("--machines", type=int, default=4, choices=range(1, 6))
    ap.add_argument("--report", type=float, default=5, help="seconds between records (firmware: 30)")
    ap.add_argument("--duration", type=float, default=0, help="stop after this many seconds")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-cli", action="store_true", help="no interactive prompt")
    a = ap.parse_args(argv)
    if len(a.api_key) < 16:
        raise SystemExit("Need the server's API_KEY: --api-key, $API_KEY or server/.env")
    factory = Factory(a)
    worker = threading.Thread(target=factory.run, daemon=True)
    worker.start()
    print(f"[SIMULATED] {len(factory.machines)} machines posting to {a.server} every {a.report:g} s. "
          "Type help.", flush=True)
    if a.duration:
        threading.Timer(a.duration, factory.stop.set).start()
    if not a.no_cli and sys.stdin.isatty():
        while not factory.stop.is_set():
            try:
                line = input("factory> ")
            except EOFError:
                break
            try:
                handle(factory, line)
            except ValueError as e:
                print(e)
        factory.stop.set()
    worker.join()
    print(f"Stopped. Posted {factory.posted} records, {factory.failed} failures.")
    return 0 if factory.posted else 1


if __name__ == "__main__":
    sys.exit(main())
