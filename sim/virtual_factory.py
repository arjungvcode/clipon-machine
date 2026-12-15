#!/usr/bin/env python3
"""Virtual factory: simulated clip-on monitors that post to the real server.

Python 3.9+ standard library only. Every simulated machine synthesises a 50 Hz
CT waveform (VFD harmonics, load ripple, motor inrush), a 3-axis accelerometer
capture (spindle tone, cutting chatter, a neighbour's floor shock, tool knocks)
and a gravity vector, runs the same engine as the firmware (the Python port in
sim/engine.py of firmware/monitor/monitor_core.h: 256-point FFT bands, six
features, centroid classifier, hysteresis, cycle counter, fault matrix) and
posts the firmware JSON, HMAC-signed, to /api/telemetry. It also polls /api/command, so the dashboard's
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

import engine as eng

# Keep in step with firmware/monitor/monitor_core.h and server/app.py.
STATES = ("OFF", "IDLE", "ACTIVE", "FAULT", "DETACHED")
FW = "sim-2.2.0"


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
    # idle A, work A, idle mg, work mg, mean work min, mean idle min, cycle s, cutting s of each cycle,
    # cycle source (0 activity score, 1 current: what the installer sets for a fast press)
    "lathe": (3.5, 6.5, 28, 240, 6, 2, 30, 22, 0),
    "press": (5.0, 9.0, 40, 420, 4, 2, 5, 2, 1),
    "cnc": (6.0, 11.0, 55, 160, 12, 3, 45, 36, 0),
    "drill": (1.8, 3.2, 20, 190, 3, 4, 18, 11, 0),
}
APV = 2000 / 47          # SCT-013-000 with the 47 ohm burden
AXIS_W = (0.6, 0.64, 0.48)   # how a tone spreads over the three axes (unit norm)
ROUND_S = 0.5            # one CT window plus one accelerometer capture; two per tick
VOLTS, PHASES, PF_IDLE, PF_ACTIVE = 415, 3, 0.25, 0.75
_MODEL_CACHE = {}


def watts(amps, pf):
    return (1.732 if PHASES == 3 else 1.0) * VOLTS * amps * pf


class Machine:
    def __init__(self, factory, device, profile, rng):
        self.f, self.device, self.rng, self.profile = factory, device, rng, profile
        (self.idle_a, self.work_a, self.idle_mg, self.work_mg, self.work_min,
         self.idle_min, self.cycle_s, self.cut_s, self.cyc_src) = PROFILES[profile]
        self.mode, self.mode_until, self.work_since = "idle", 0.0, 0.0
        self.forced = None             # (mode, until) set by a CLI command
        self.detached = self.ct_unplugged = False
        self.wear = 1.0                # multiplies working vibration and current
        self.spike = False             # bearing fault: raises idle vibration
        self.fault_mode = None         # "stall" or "dry" while working
        self.knocks = False            # an operator is changing tools or fixtures
        self.slow = 1.0                # cycle-time degradation factor
        self.shock_mg = 0.0            # extra floor shock from a neighbour's press (peak mg)
        self.vfd = False               # 30% 3rd/5th harmonics in the current
        self.cut_always = False        # calibration: the operator keeps the tool in the cut
        self.dropout_until = 0.0
        self.mounted = [rng.uniform(-80, 80), rng.uniform(-80, 80), 995.0]
        self.model = None
        self._reset_engines()
        self.detach = DetachDetector()
        self.anomaly_count, self.anomaly = 0, False
        self.prev_on, self.prev_mode, self.on_since = False, "off", 0.0
        self.boot, self.seq = rng.randrange(1, 2 ** 31), 0
        self.acc = self._blank()
        self.cycles_at_report = 0
        self.flags_seen = 0
        self.attend = eng.AttendanceTracker.NONE
        self.start = time.time()
        self.outbox = []
        self.state, self.amps, self.vib, self.conf = "OFF", 0.0, 0.0, 0.0
        self.bands = (0.0, 0.0, 0.0)
        self.cal_msg, self.cal_step, self.cal_until, self.cal_stats = "calibrated", None, 0, {}
        self.cal_t0 = 0.0
        self.lock = threading.Lock()
        self.model = self._factory_model()

    def _reset_engines(self):
        self.engine = eng.StateEngine()
        self.features = eng.FeatureAggregator()
        self.attendance = eng.AttendanceTracker()
        self.faults = eng.FaultMatrix()
        self.ctmm = eng.CtMismatch()
        self.cycles = eng.CycleCounter()
        self.startup = eng.StartupForensics()
        self.ct_fault = False
        self.last_tick_ms = None

    @staticmethod
    def _blank():
        return {k: 0.0 for k in ("off_s", "idle_s", "active_s", "fault_s", "detached_s", "idle_wh",
                                 "active_wh", "setup_s", "abandoned_s", "a_sum", "mg_sum", "n",
                                 "lo", "mi", "hi", "bn")}

    # ----- the factory calibration: what a technician does with the three buttons -----

    def _factory_model(self):
        if self.profile in _MODEL_CACHE:
            return _MODEL_CACHE[self.profile]
        saved = self.rng, self.wear, self.fault_mode, self.knocks, self.slow, self.shock_mg, self.vfd
        self.rng = random.Random(7)
        self.wear, self.fault_mode, self.knocks, self.slow, self.shock_mg, self.vfd = 1.0, None, False, 1.0, 0.0, False
        stats = {}
        self.cut_always = self.cycle_s > 10   # a press is calibrated while it cycles
        for step, mode in (("OFF", "off"), ("IDLE", "idle"), ("ACTIVE", "work")):
            st, agg = eng.FeatureStats(), eng.FeatureAggregator()
            t = 1000.0
            for k in range(2 * 20):
                ct, vb, _ = self._synth(t, mode, t - 100 if mode != "off" else 0, False, 0.0)
                if agg.add(int((t + ROUND_S) * 1000), ct, vb) and t - 1000.0 >= eng.CAL_SETTLE_S:
                    st.add(agg.get())
                t += ROUND_S
            stats[step] = st
        self.rng, self.wear, self.fault_mode, self.knocks, self.slow, self.shock_mg, self.vfd = saved
        self.cut_always = False
        model, msg = eng.build_model(stats["OFF"], stats["IDLE"], stats["ACTIVE"])
        assert model, msg
        _MODEL_CACHE[self.profile] = model
        return model

    # ----- physics -----

    def _pick_mode(self, now):
        if self.forced and now < self.forced[1]:
            return self.forced[0]
        if self.forced:
            self.forced = None
            self.fault_mode, self.knocks = None, False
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

    def _load(self, mode, now):
        """(amps RMS, spindle rms mg, chatter rms mg, ripple depth) for this half second."""
        if mode == "off":
            return 0.0, 0.0, 0.0, 0.0
        cutting = False
        if mode == "work":
            cyc = self.cycle_s * self.slow
            cutting = self.cut_always or ((now - self.work_since) % cyc) < self.cut_s * self.slow
        if mode == "work" and self.fault_mode == "stall":
            return self.work_a * 2.4, 0.0, 0.0, 0.0           # rotor locked: no vibration
        if mode == "work" and self.fault_mode == "dry":
            return self.work_a, self.idle_mg, 0.0, 0.02        # air cutting: current but no chatter
        if cutting:
            chatter = math.sqrt(max(self.work_mg ** 2 - self.idle_mg ** 2, 25.0)) * self.wear
            return self.work_a * self.wear, self.idle_mg * 1.1, chatter, 0.12
        spin = self.idle_mg * (2.5 if self.spike else 1.0)
        return self.idle_a, spin, 0.0, 0.0

    def _synth(self, t, mode, on_since, knock, neighbour_mg):
        """One 0.5 s round: a 200 ms CT window (800 samples at 4 kHz) and a 256-sample
        accelerometer capture (800 Hz). Returns (ct, bands, impacts)."""
        rng = self.rng
        amps, spin, chatter, depth = self._load(mode, t)
        if mode != "off" and t - on_since < 3.0:
            amps *= 1 + 5 * math.exp(-(t - on_since) / 0.6)            # motor inrush
        h3, h5 = (0.3, 0.3) if self.vfd else (0.02, 0.01)
        ripple_hz = 1.7
        if self.ct_unplugged:
            amps = 0.0
        a_pk = amps * math.sqrt(2) / (1 + (h3 * h3 + h5 * h5) / 2) ** 0.5 / APV * 1000
        samples = []
        for k in range(800):
            tt = t + k / 4000
            w = 2 * math.pi * 50 * tt
            env = 1 + depth * math.sin(2 * math.pi * ripple_hz * tt)
            samples.append(1650 + a_pk * env * (math.sin(w) + h3 * math.sin(3 * w) + h5 * math.sin(5 * w))
                           + rng.gauss(0, 3))
        ct = eng.ct_window(samples, APV, 0.15)
        # accelerometer
        pk_spin, pk_chat = spin * math.sqrt(2), chatter * math.sqrt(2)
        noise = 4.0 if mode != "off" else 3.0
        shock_pk = 0.0
        if self.shock_mg > 0:
            shock_pk = self.shock_mg
        elif neighbour_mg > 120 and rng.random() < 0.35:
            shock_pk = 0.5 * neighbour_mg
        shock_t0 = rng.uniform(0, 0.15)
        knock_t0 = rng.uniform(0.0, 0.2)
        axes = [[0.0] * 256 for _ in range(3)]
        wander = 1 + 0.3 * math.sin(2 * math.pi * 0.2 * t)
        for k in range(256):
            tt = t + k / 800
            spin_v = pk_spin * math.sin(2 * math.pi * 58 * tt) if pk_spin else 0.0
            chat_v = pk_chat * math.sin(2 * math.pi * 171 * tt) * (0.75 + 0.25 * math.sin(2 * math.pi * 1.7 * tt)) if pk_chat else 0.0
            ts = k / 800 - shock_t0
            shock_v = (shock_pk * math.exp(-ts / 0.08) * (math.sin(2 * math.pi * 13.5 * ts) +
                       0.2 * math.sin(2 * math.pi * 70 * ts))) if shock_pk and ts >= 0 else 0.0
            tk = k / 800 - knock_t0
            knock_v = (250 * math.exp(-tk / 0.006) * (math.sin(2 * math.pi * 210 * tk) +
                       0.7 * math.sin(2 * math.pi * 330 * tk))) if knock and tk >= 0 else 0.0
            base = spin_v * (wander if self.profile == "lathe" and mode == "work" else 1.0) + chat_v
            for a in range(3):
                axes[a][k] = (self.mounted[a] if not self.detached else 0.0) + AXIS_W[a] * (base + shock_v) \
                    + (AXIS_W[(a + 1) % 3] * knock_v) + rng.gauss(0, noise)
        vb = eng.analyze_bands(axes, 800.0)
        imp = eng.detect_impacts(axes, 800.0, vb["shock"])
        return ct, vb, imp

    def tick(self, now, neighbour_mg):
        mode = self._pick_mode(now)
        if mode == "work" and self.prev_mode != "work":
            self.work_since = now
        on = mode != "off"
        if on and not self.prev_on:
            self.on_since = now
        self.prev_on, self.prev_mode = on, mode
        knock = self.knocks and mode != "work"
        g = list(self.mounted)
        if self.detached:  # hanging on its cable
            g = [self.rng.uniform(-200, 200), 650 + self.rng.uniform(-80, 80), 300 + self.rng.uniform(-80, 80)]
        now_ms = int(now * 1000)
        ticked, impacts = False, 0
        ct = vb = None
        for r in range(2):
            t = now + r * ROUND_S
            do_knock = knock and self.rng.random() < 0.35
            ct, vb, (n_imp, _) = self._synth(t, mode, self.on_since, do_knock, neighbour_mg)
            impacts += n_imp
            if not self.detached:
                if self.features.add(int((t + ROUND_S) * 1000), ct, vb):
                    ticked = True
                self.startup.update(int((t + ROUND_S) * 1000), ct["amps"], self.model["idle_amps"],
                                    self.model["on_amps"], self.model["off_amps"])
        detached = self.detach.update(g, self.mounted)
        state = None
        dt = self.f.tick_s
        credit = {"s": [0.0] * 3, "ws": [0.0] * 3}
        if detached:
            self._credit(self.engine.flush())
            self.cycles.update(now_ms, 0, False)
            self.ctmm, self.ct_fault = eng.CtMismatch(), False
            state = eng.DETACHED
            self.acc["detached_s"] += dt
            self.last_tick_ms = None
        elif ticked:
            f = self.features.get()
            tdt = dt if self.last_tick_ms is None else (now_ms - self.last_tick_ms) / 1000.0
            self.last_tick_ms = now_ms
            c0 = eng.classify(f, self.model)
            w = watts(f[eng.F_IRMS], PF_ACTIVE if c0[0] == eng.ACTIVE else PF_IDLE)
            cr = self.engine.update(now_ms, tdt, f, self.model, w)
            work = math.hypot(f[eng.F_VMID], f[eng.F_VHIGH])
            self.ct_fault = self.ctmm.update(now_ms, self.engine.on, work, self.model)
            if self.ct_fault:
                self.acc["fault_s"] += cr["s"][0]
                cr["s"][0] = cr["ws"][0] = 0.0
            self._credit(cr)
            if self.engine.state == eng.ACTIVE and not self.engine.masked:
                self.acc["a_sum"] += f[eng.F_IRMS]
                self.acc["mg_sum"] += work
                self.acc["n"] += 1
            self.flags_seen |= self.faults.update(int(tdt * 1000), self.engine.state, self.engine.masked,
                                                  100.0 * self.engine.active_score(), f, self.model)
            env = (self.engine.active_score() if self.cyc_src == 0 else f[eng.F_IRMS] if self.cyc_src == 1 else work)
            self.cycles.update(now_ms, env, self.engine.on and not self.engine.masked)
            if impacts:
                self.attendance.add_impacts(now_ms, impacts)
            kind, back = self.attendance.update(now_ms, self.engine.state,
                                                self.engine.raw == eng.IDLE and self.engine.confidence() >= 60)
            self.attend = kind
            if kind == eng.AttendanceTracker.SETUP:
                self.acc["setup_s"] += tdt
            elif kind == eng.AttendanceTracker.ABANDONED:
                self.acc["abandoned_s"] += tdt + back
            self.acc["lo"] += f[eng.F_VLOW]
            self.acc["mi"] += f[eng.F_VMID]
            self.acc["hi"] += f[eng.F_VHIGH]
            self.acc["bn"] += 1
            self.conf = self.engine.confidence()
            state = eng.FAULT if self.ct_fault else self.engine.state
            if (state == eng.IDLE and self.engine.raw == eng.IDLE and not self.engine.masked
                    and not vb["shock"]):  # anomaly: idle vibration vs baseline
                idle_work = math.hypot(self.model["c"][1]["mean"][eng.F_VMID],
                                       self.model["c"][1]["mean"][eng.F_VHIGH])
                v = math.hypot(f[eng.F_VMID], f[eng.F_VHIGH])
                bad = v > 2 * idle_work and v - idle_work > 10
                self.anomaly_count = min(self.anomaly_count + 1, 30) if bad else max(self.anomaly_count - 1, 0)
                self.anomaly = self.anomaly_count >= 30 or (self.anomaly and self.anomaly_count > 0)
        if state is None:  # no new feature this tick (cannot happen at 1 s ticks) or none yet
            state = self.engine.state
        if ct is not None:
            self._calibration(now, ticked and not detached, ct, vb)
        with self.lock:
            self.state, self.amps = eng.STATE_NAMES[state], ct["amps"] if ct else 0.0
            self.vib = vb["work"] if vb else 0.0
            self.bands = (vb["low"], vb["mid"], vb["high"]) if vb else (0.0, 0.0, 0.0)
        return self.vib

    def _credit(self, cr):
        a = self.acc
        a["off_s"] += cr["s"][0]
        a["idle_s"] += cr["s"][1]
        a["active_s"] += cr["s"][2]
        a["idle_wh"] += cr["ws"][1] / 3600
        a["active_wh"] += cr["ws"][2] / 3600

    # ----- calibration from the dashboard buttons -----

    def _calibration(self, now, ticked, ct, vb):
        if not self.cal_step:
            return
        if ticked and now - self.cal_t0 >= eng.CAL_SETTLE_S:
            self.cal_stats[self.cal_step].add(self.features.get())
        if now >= self.cal_until:
            step = self.cal_step
            self.cal_step = None
            self.cut_always = False
            st = self.cal_stats[step]
            if st.n < eng.CAL_MIN_SAMPLES:
                self.cal_msg = "step failed: too few good readings"
                return
            self.cal_msg = f"{step} done: {st.mean[eng.F_IRMS]:.2f} A, {math.hypot(st.mean[eng.F_VMID], st.mean[eng.F_VHIGH]):.0f} mg"
            if all(k in self.cal_stats and self.cal_stats[k].n >= eng.CAL_MIN_SAMPLES
                   for k in ("OFF", "IDLE", "ACTIVE")):
                model, msg = eng.build_model(self.cal_stats["OFF"], self.cal_stats["IDLE"], self.cal_stats["ACTIVE"])
                if model:
                    self.model = model
                    self._reset_engines()
                    self.cal_msg = f"saved: on at {model['on_amps']:.2f} A, idle {model['idle_amps']:.1f} A, working {model['active_amps']:.1f} A"
                else:
                    self.cal_msg = msg
                self.cal_stats = {}

    def command(self, cmd, now):
        steps = {"cal_off": ("OFF", "off"), "cal_idle": ("IDLE", "idle"), "cal_active": ("ACTIVE", "work")}
        if cmd in steps:
            step, mode = steps[cmd]
            self.cal_step, self.cal_until, self.cal_t0 = step, now + 20, now
            self.cal_stats[step] = eng.FeatureStats()
            self.forced = (mode, now + 22)  # the simulated operator obliges
            self.cut_always = step == "ACTIVE" and self.cycle_s > 10
            self.cal_msg = f"recording {step} for 20 s"
        elif cmd == "cal_abort":
            self.cal_step, self.cal_msg = None, "stopped"
        elif cmd == "cal_clear":
            self.cal_stats, self.cal_msg = {}, "cleared: not calibrated"

    def report(self, now):
        with self.lock:
            a, self.acc = self.acc, self._blank()
            self.seq += 1
            cycles = self.cycles.count - self.cycles_at_report
            self.cycles_at_report = self.cycles.count
            flags = self.flags_seen | self.faults.flags()
            self.flags_seen = 0
            bn = a["bn"]
            sub = eng.AttendanceTracker
            rec = {"v": 3, "device": self.device, "boot": self.boot, "seq": self.seq,
                   "off_s": round(a["off_s"], 1), "idle_s": round(a["idle_s"], 1),
                   "active_s": round(a["active_s"], 1), "fault_s": round(a["fault_s"], 1),
                   "detached_s": round(a["detached_s"], 1), "idle_wh": round(a["idle_wh"], 3),
                   "active_wh": round(a["active_wh"], 3), "amps": round(self.amps, 2),
                   "vib_mg": round(self.vib, 1), "peak_hz": 24.5,
                   "active_amps": round(a["a_sum"] / a["n"], 2) if a["n"] else 0,
                   "active_mg": round(a["mg_sum"] / a["n"], 1) if a["n"] else 0,
                   "vib_low_hz": round(a["lo"] / bn, 1) if bn else 0,
                   "vib_mid_hz": round(a["mi"] / bn, 1) if bn else 0,
                   "vib_high_hz": round(a["hi"] / bn, 1) if bn else 0,
                   "cycle_count": cycles, "last_cycle_ms": self.cycles.last_cycle_ms,
                   "inrush_peak_a": round(self.startup.last_peak, 2), "ramp_ms": self.startup.last_ramp_ms,
                   "starts": self.startup.starts, "ramp_timeout": self.startup.last_timed_out,
                   "conf": round(self.conf), "flags": flags,
                   "setup_s": round(a["setup_s"], 1), "abandoned_s": round(a["abandoned_s"], 1),
                   "idle_sub": {sub.SETUP: "IDLE_SETUP", sub.ABANDONED: "IDLE_ABANDONED"}.get(self.attend, "")
                   if self.state in ("IDLE", "OFF") else "",
                   "heap_free": 150000 + self.rng.randrange(-4000, 4000),
                   "uptime_s": max(0, int(now - self.start)), "reset_reason": "POWERON",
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
        data = json.dumps(body, separators=(",", ":")).encode() if body is not None else None
        # Signed like the firmware: the API key never crosses the wire.
        # Telemetry signs the body, command polls sign "cmd:<device>".
        signed = data if data is not None else b"cmd:" + path.split("device=")[-1].encode()
        req = urllib.request.Request(self.args.server.rstrip("/") + path, data,
                                     {"X-Signature": eng.sign(self.args.api_key, signed),
                                      "X-Device": body["device"] if body else path.split("device=")[-1],
                                      "Content-Type": "application/json"})
        if getattr(self.args, "legacy_auth", False):
            req.add_header("X-Api-Key", self.args.api_key)
            req.remove_header("X-signature")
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
  spike <m> / heal <m>         bearing fault: idle vibration x2.5 (anomaly); heal clears every fault
  stall <m> [min]              rotor jam: current x2.4, no vibration (MOTOR_STALL_JAM)
  dry <m> [min]                air cutting: working current, no chatter (GHOST_ACTIVE_DRY_RUN)
  setup <m> [min]              idle with an operator knocking tools (IDLE_SETUP)
  abandon <m> [min]            idle, powered, nobody around (IDLE_ABANDONED after 10 min)
  slowcycle <m> [pct]          cycle time grows by pct (default 40): worn tool or feed problem
  shock <m> [mg]               neighbour punch press: floor shock of mg peak (default 400)
  vfd <m> / novfd <m>          30% 3rd and 5th harmonics in the current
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
            flags = "/".join(n for b, n in eng.FAULT_NAMES.items() if m.faults.flags() & b)
            print(f"  {m.device:9} {m.state:9} {m.amps:6.2f} A {m.vib:6.0f} mg  conf {m.conf:3.0f}  "
                  f"parts {m.cycles.count:4}  buffered {len(m.outbox):3}  {flags}{extra}")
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
        elif cmd == "spike":
            m.spike = True
        elif cmd == "heal":
            m.spike, m.wear, m.slow, m.shock_mg, m.fault_mode, m.knocks, m.vfd = False, 1.0, 1.0, 0.0, None, False, False
            m.forced = None
        elif cmd in ("stall", "dry"):
            m.fault_mode = cmd
            m.forced = ("work", now + 60 * float(val or 5))
        elif cmd in ("setup", "abandon"):
            m.knocks = cmd == "setup"
            m.fault_mode = None
            m.forced = ("idle", now + 60 * float(val or (5 if cmd == "setup" else 15)))
        elif cmd == "slowcycle":
            m.slow = 1 + float(val or 40) / 100
        elif cmd == "shock":
            m.shock_mg = float(val or 400)
        elif cmd in ("vfd", "novfd"):
            m.vfd = cmd == "vfd"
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
