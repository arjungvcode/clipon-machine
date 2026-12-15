"""Python port of the accuracy engine and physical-intelligence code in
firmware/monitor/monitor_core.h. Standard library only. [SIMULATED]

Keep this file in step with the C++ header: the constants, the formulas and the
order of operations are the same on purpose. test_sim.py checks the numbers the C++
tests print (band separation, HMAC) so a drift shows up as a failing test.
"""
import cmath
import math

OFF, IDLE, ACTIVE, FAULT, DETACHED = range(5)
STATE_NAMES = ("OFF", "IDLE", "ACTIVE", "FAULT", "DETACHED")

NFEAT = 6
F_IRMS, F_ISTD, F_ICREST, F_VLOW, F_VMID, F_VHIGH = range(6)

BAND_FFT_N = 256
BAND_LOW_MAX_HZ = 20.0
BAND_MID_MAX_HZ = 120.0
SHOCK_RATIO = 3.0
SHOCK_MIN_MG = 30.0
BAND_EDGES_HZ = (10, 50, 120, 300, 750)

FEAT_W = (0.8, 0.8, 0.2, 0.1, 0.5, 0.6)
FEAT_FLOOR = (0.12, 0.08, 0.10, 10.0, 10.0, 8.0)
FEAT_REL = (0.03, 0.0, 0.0, 0.20, 0.20, 0.20)
SD_MARGIN = 1.5
CAL_MIN_SAMPLES = 8
CAL_SETTLE_S = 5.0

FLT_MOTOR_STALL_JAM, FLT_GHOST_ACTIVE_DRY_RUN, FLT_TOOL_BEARING_WEAR = 1, 2, 4
FAULT_NAMES = {1: "MOTOR_STALL_JAM", 2: "GHOST_ACTIVE_DRY_RUN", 4: "TOOL_BEARING_WEAR",
               8: "DRY_RUN_CAVITATION", 16: "DOUBLE_HIT"}


# ---------- vibration ----------

def fft(x):
    """Radix-2 FFT of a list of complex numbers (length a power of two)."""
    n = len(x)
    if n == 1:
        return x
    even, odd = fft(x[0::2]), fft(x[1::2])
    out = [0j] * n
    for k in range(n // 2):
        t = cmath.exp(-2j * math.pi * k / n) * odd[k]
        out[k], out[k + n // 2] = even[k] + t, even[k] - t
    return out


_HANN = [0.5 - 0.5 * math.cos(2 * math.pi * i / BAND_FFT_N) for i in range(BAND_FFT_N)]
_TWIDDLE_OK = True


def analyze_bands(axes, sample_hz, shock_ratio=SHOCK_RATIO):
    """axes: three lists of n samples in mg, n a multiple of 256. Port of analyzeBands()."""
    n = len(axes[0])
    out = {"low": 0.0, "mid": 0.0, "high": 0.0, "work": 0.0, "gated": 0.0, "shock": False,
           "fine": [0.0] * 4, "peak_hz": 0.0}
    if n < BAND_FFT_N or sample_hz <= 0:
        return out
    segs = n // BAND_FFT_N
    power = [0.0] * (BAND_FFT_N // 2)
    scale = 2.0 / (BAND_FFT_N * BAND_FFT_N * 0.375)
    for ax in axes:
        for s in range(segs):
            seg = ax[s * BAND_FFT_N:(s + 1) * BAND_FFT_N]
            mean = sum(seg) / BAND_FFT_N
            spec = fft([complex((v - mean) * w, 0) for v, w in zip(seg, _HANN)])
            for i in range(1, BAND_FFT_N // 2):
                power[i] += abs(spec[i]) ** 2 * scale / segs
    low = mid = high = 0.0
    bin_hz = sample_hz / BAND_FFT_N
    fine, peak, peak_hz = [0.0] * 4, 0.0, 0.0
    for i in range(1, BAND_FFT_N // 2):
        f = i * bin_hz
        if f < BAND_LOW_MAX_HZ:
            low += power[i]
        elif f < BAND_MID_MAX_HZ:
            mid += power[i]
        else:
            high += power[i]
        for b in range(4):
            if BAND_EDGES_HZ[b] <= f < BAND_EDGES_HZ[b + 1]:
                fine[b] += power[i]
                if power[i] > peak:
                    peak, peak_hz = power[i], f
    out.update(low=math.sqrt(low), mid=math.sqrt(mid), high=math.sqrt(high),
               work=math.sqrt(mid + high), fine=[math.sqrt(v) for v in fine], peak_hz=peak_hz)
    out["shock"] = out["low"] > SHOCK_MIN_MG and out["low"] > shock_ratio * out["work"]
    out["gated"] = 0.0 if out["shock"] else out["work"]
    return out


def detect_impacts(axes, sample_hz, floor_shock):
    """Port of detectImpacts(): brief sharp bursts in the second difference. Returns (count, peak)."""
    n = len(axes[0])
    if n < 64 or n > BAND_FFT_N * 4 or sample_hz <= 0 or floor_shock:
        return 0, 0.0
    m = n - 2
    v = []
    for i in range(m):
        s2 = 0.0
        for a in axes:
            d = a[i + 2] - 2 * a[i + 1] + a[i]
            s2 += d * d
        v.append(math.sqrt(s2))
    quiet = sorted(v)[m // 2]
    thr = max(40.0, 4.5 * quiet)
    gap = int(0.04 * sample_hz) + 1
    max_width = int(0.030 * sample_hz) + 1
    count, peak_all, i = 0, 0.0, 0
    while i < m:
        if v[i] < thr:
            i += 1
            continue
        end, last_hit, peak = i, i, v[i]
        while end < m and end - last_hit <= gap:
            if v[end] >= thr:
                last_hit = end
                peak = max(peak, v[end])
            end += 1
        width = sum(1 for k in range(i, end) if v[k] >= 0.3 * peak)
        if width <= max_width:
            count += 1
            peak_all = max(peak_all, peak)
        i = end
    return count, peak_all


# ---------- current ----------

def ct_window(samples_mv, amps_per_volt, noise_amps):
    """Port of ctWindow(): true RMS amps, peak and crest of one window."""
    n = len(samples_mv)
    mean = sum(samples_mv) / n
    sq = sum((x - mean) ** 2 for x in samples_mv) / n
    raw = math.sqrt(sq) / 1000 * amps_per_volt
    p = raw * raw - noise_amps * noise_amps
    amps = math.sqrt(p) if p > 0 else 0.0
    peak = max(abs(x - mean) for x in samples_mv) / 1000 * amps_per_volt
    crest = peak / amps if amps >= 0.3 else 1.4142
    return {"amps": amps, "peak": peak, "crest": crest}


class FeatureAggregator:
    HIST = 8

    def __init__(self, window_ms=1000):
        self.window_ms, self.started = window_ms, False
        self.start_ms = 0
        self.hist = []
        self.sum_sq = self.crest_sum = 0.0
        self.vib_sq = [0.0] * 3
        self.held = [0.0] * 3
        self.n = 0
        self.out = [0.0] * NFEAT

    def add(self, now_ms, ct, vb):
        if not self.started:
            self.start_ms, self.started = now_ms, True
        self.hist = (self.hist + [ct["amps"]])[-self.HIST:]
        self.sum_sq += ct["amps"] ** 2
        self.crest_sum += ct["crest"]
        if not vb["shock"]:
            self.held = [vb["low"], vb["mid"], vb["high"]]
        for k in range(3):
            self.vib_sq[k] += self.held[k] ** 2
        self.n += 1
        if now_ms - self.start_ms < self.window_ms:
            return False
        o = self.out
        o[F_IRMS] = math.sqrt(self.sum_sq / self.n)
        mean = sum(self.hist) / len(self.hist)
        var = sum((h - mean) ** 2 for h in self.hist) / len(self.hist)
        o[F_ISTD] = math.sqrt(var) if len(self.hist) > 1 else 0.0
        o[F_ICREST] = self.crest_sum / self.n
        for k in range(3):
            o[F_VLOW + k] = math.sqrt(self.vib_sq[k] / self.n)
        self.sum_sq = self.crest_sum = 0.0
        self.vib_sq = [0.0] * 3
        self.n, self.start_ms = 0, now_ms
        return True

    def get(self):
        return list(self.out)


# ---------- calibration and classifier ----------

class FeatureStats:
    """Welford running mean and variance of the six features."""

    def __init__(self):
        self.n, self.mean, self.m2 = 0, [0.0] * NFEAT, [0.0] * NFEAT

    def add(self, f):
        self.n += 1
        for k in range(NFEAT):
            d = f[k] - self.mean[k]
            self.mean[k] += d / self.n
            self.m2[k] += d * (f[k] - self.mean[k])


def centroid_of(st):
    sd = [math.sqrt(st.m2[k] / (st.n - 1)) if st.n > 1 else 0.0 for k in range(NFEAT)]
    return {"mean": list(st.mean), "sd": sd}


def feat_sigma(c, k):
    s = c["sd"][k] * SD_MARGIN
    return max(s, FEAT_FLOOR[k], FEAT_REL[k] * abs(c["mean"][k]))


def class_distance(f, c):
    return sum(FEAT_W[k] * ((f[k] - c["mean"][k]) / feat_sigma(c, k)) ** 2 for k in range(NFEAT))


def build_model(off, idle, active):
    """Port of buildModel(). Returns (model or None, message)."""
    if min(off.n, idle.n, active.n) < CAL_MIN_SAMPLES:
        return None, "too few good readings in a step: check sensors and repeat it"
    gap = idle.mean[F_IRMS] - off.mean[F_IRMS]
    if gap < 0.3 or idle.mean[F_IRMS] < off.mean[F_IRMS] * 2:
        return None, ("idle current is too close to off current: is the CT around one "
                      "live conductor, with the jaws closed?")
    m = {"c": [centroid_of(off), centroid_of(idle), centroid_of(active)],
         "idle_amps": idle.mean[F_IRMS], "active_amps": active.mean[F_IRMS],
         "on_amps": off.mean[F_IRMS] + 0.4 * gap, "off_amps": off.mean[F_IRMS] + 0.25 * gap}
    if (class_distance(m["c"][2]["mean"], m["c"][1]) < 12 or
            class_distance(m["c"][1]["mean"], m["c"][2]) < 12):
        return None, ("idle and working look the same on both sensors: move the "
                      "accelerometer closer to the tool or spindle bearing")
    return m, "ok"


def classify(f, m):
    """Returns (state, confidence 0-100, posterior [p_off, p_idle, p_active])."""
    d = [class_distance(f, c) for c in m["c"]]
    dmin = min(d)
    best = d.index(dmin)
    p = [math.exp(-(x - dmin) / 2) for x in d]
    tot = sum(p)
    p = [x / tot for x in p]
    fit = math.exp(-max(0.0, dmin - 7.8) / 8.0)
    return best, 100.0 * p[best] * fit, p


# ---------- state engine ----------

class EngineConfig:
    def __init__(self, active_entry_ms=2000, idle_grace_ms=30000, off_entry_ms=3000,
                 on_entry_ms=1000, inrush_mask_ms=3000, min_confidence=15.0):
        self.active_entry_ms, self.idle_grace_ms = active_entry_ms, idle_grace_ms
        self.off_entry_ms, self.on_entry_ms = off_entry_ms, on_entry_ms
        self.inrush_mask_ms, self.min_confidence = inrush_mask_ms, min_confidence


class StateEngine:
    """Port of StateEngine: asymmetric hysteresis with backdated accounting."""

    def __init__(self, cfg=None):
        self.c = cfg or EngineConfig()
        self.cls = (OFF, 0.0, [1.0, 0.0, 0.0])
        self.state = self.raw = OFF
        self.init = self.on = self.have_prev = self.masked = False
        self.cand, self.cand_ms, self.mask_until = -1, 0, 0
        self.pend_s, self.pend_ws = [0.0] * 3, [0.0] * 3
        self.inrush_peak = self.low_conf_s = 0.0

    def confidence(self):
        return self.cls[1]

    def active_score(self):
        return self.cls[2][2]

    def _settle(self, cr, confirmed):
        for i in range(3):
            to = i if confirmed else self.state
            cr["s"][to] += self.pend_s[i]
            cr["ws"][to] += self.pend_ws[i]
            self.pend_s[i] = self.pend_ws[i] = 0.0

    def _confirm_ms(self, frm, to):
        if to == ACTIVE:
            return self.c.active_entry_ms
        if to == OFF:
            return self.c.off_entry_ms
        return self.c.idle_grace_ms if frm == ACTIVE else self.c.on_entry_ms

    def update(self, now_ms, dt_s, f, m, watts):
        cr = {"s": [0.0] * 3, "ws": [0.0] * 3}
        self.cls = classify(f, m)
        self.raw = self.cls[0]
        on = f[F_IRMS] >= (m["off_amps"] if self.on else m["on_amps"])
        if not self.init:
            self.init = True
            self.state = (IDLE if self.cls[0] == OFF else self.cls[0]) if on else OFF
        if on and not self.on and self.have_prev:
            self._settle(cr, False)
            self.state = IDLE
            self.mask_until = now_ms + self.c.inrush_mask_ms
            self.inrush_peak = 0.0
        self.on, self.have_prev = on, True
        if not on:
            self.raw = OFF
        elif self.raw == OFF:
            self.raw = IDLE
        self.masked = self.mask_until - now_ms > 0 and on
        if self.masked:
            self.raw = IDLE
            self.inrush_peak = max(self.inrush_peak, f[F_IRMS])
        elif on and self.cls[1] < self.c.min_confidence:
            self.raw = self.state
            self.low_conf_s += dt_s
        else:
            self.low_conf_s = 0.0
        if self.raw == self.state:
            self._settle(cr, False)
            cr["s"][self.state] += dt_s
            cr["ws"][self.state] += watts * dt_s
            self.cand = -1
        else:
            if self.raw != self.cand:
                self.cand, self.cand_ms = self.raw, 0
            self.cand_ms += int(dt_s * 1000 + 0.5)
            self.pend_s[self.raw] += dt_s
            self.pend_ws[self.raw] += watts * dt_s
            if self.cand_ms >= self._confirm_ms(self.state, self.raw):
                self._settle(cr, True)
                self.state, self.cand = self.raw, -1
        return cr

    def flush(self):
        cr = {"s": [0.0] * 3, "ws": [0.0] * 3}
        self._settle(cr, True)
        return cr


# ---------- cycle counter ----------

class CycleCounter:
    def __init__(self, min_cycle_ms=3000, debounce_ms=500, max_cycle_ms=600000, tau_ms=120000,
                 min_span=0.5, min_rel_span=0.3):
        self.min_cycle_ms, self.debounce_ms, self.max_cycle_ms = min_cycle_ms, debounce_ms, max_cycle_ms
        self.tau_ms, self.min_span, self.min_rel_span = tau_ms, min_span, min_rel_span
        self.init = self.high = self.pending = self.pending_to = self.have_start = False
        self.floor = self.ceil = 0.0
        self.last_ms = self.pending_since = self.start_ms = 0
        self.last_cycle_ms = self.count = 0

    def update(self, now_ms, x, enabled=True):
        if not self.init:
            if not enabled:
                self.last_ms = now_ms
                return False
            self.floor = self.ceil = x
            self.last_ms, self.init = now_ms, True
        alpha = min(1.0, (now_ms - self.last_ms) / (self.tau_ms or 1))
        self.last_ms = now_ms
        if not enabled:   # not learned from either: a motor-start surge would hide real pulses
            self.high = self.pending = self.have_start = False
            return False
        self.floor = x if x < self.floor else self.floor + (x - self.floor) * alpha
        self.ceil = x if x > self.ceil else self.ceil - (self.ceil - x) * alpha
        span = self.ceil - self.floor
        need = max(self.min_rel_span * self.ceil, self.min_span)
        want = self.high
        if span < need:
            want = False
        elif not self.high and x >= self.floor + 0.6 * span:
            want = True
        elif self.high and x <= self.floor + 0.4 * span:
            want = False
        if want == self.high:
            self.pending = False
            return False
        if not self.pending or self.pending_to != want:
            self.pending, self.pending_to, self.pending_since = True, want, now_ms
        if now_ms - self.pending_since < self.debounce_ms:
            return False
        self.high, self.pending = want, False
        if not self.high:
            return False
        edge = self.pending_since
        if self.have_start and edge - self.start_ms < self.min_cycle_ms:
            return False
        if self.have_start and edge - self.start_ms <= self.max_cycle_ms:
            self.last_cycle_ms = edge - self.start_ms
        else:
            self.last_cycle_ms = 0
        self.start_ms, self.have_start = edge, True
        self.count += 1
        return True


# ---------- attendance, wear, fault matrix ----------

class AttendanceTracker:
    NONE, SETUP, ABANDONED = 0, 1, 2
    N = 16

    def __init__(self, window_ms=120000, min_impacts=3, abandon_ms=600000):
        self.window_ms, self.min_impacts, self.abandon_ms = window_ms, min_impacts, abandon_ms
        self.stamps, self.quiet_since, self.abandoned = [], 0, False

    def add_impacts(self, now_ms, count):
        for _ in range(count):
            self.stamps = (self.stamps + [now_ms])[-self.N:]
        if count > 0:
            self.quiet_since, self.abandoned = now_ms, False

    def update(self, now_ms, state, idle_like):
        """Returns (kind, backfill_s)."""
        if state in (ACTIVE, FAULT, DETACHED) or not idle_like:
            if state != OFF:
                self.quiet_since, self.abandoned = now_ms, False
        recent = sum(1 for t in self.stamps if now_ms - t <= self.window_ms)
        if state in (IDLE, OFF) and recent >= self.min_impacts:
            self.quiet_since, self.abandoned = now_ms, False
            return self.SETUP, 0.0
        if state == IDLE and idle_like and now_ms - self.quiet_since >= self.abandon_ms:
            back = 0.0
            if not self.abandoned:
                self.abandoned, back = True, self.abandon_ms / 1000.0
            return self.ABANDONED, back
        if state == OFF:
            self.quiet_since, self.abandoned = now_ms, False
        return self.NONE, 0.0


class WearTracker:
    def __init__(self, tau_fast_s=600, tau_slow_s=6 * 3600, learn_s=1200, amps_ratio=1.15,
                 high_ratio=1.25, sustain_s=600):
        self.tau_fast_s, self.tau_slow_s, self.learn_s = tau_fast_s, tau_slow_s, learn_s
        self.amps_ratio, self.high_ratio, self.sustain_s = amps_ratio, high_ratio, sustain_s
        self.init = self.flag = False
        self.fa = self.fv = self.ba = self.bv = self.seen_s = self.drift_s = 0.0

    def update(self, dt_s, good, i_rms, vib_high):
        if not good:
            return self.flag
        if not self.init:
            self.fa = self.ba = i_rms
            self.fv = self.bv = vib_high
            self.init = True
        af = 1 - math.exp(-dt_s / self.tau_fast_s)
        self.fa += (i_rms - self.fa) * af
        self.fv += (vib_high - self.fv) * af
        self.seen_s += dt_s
        if self.seen_s < self.learn_s:
            self.ba, self.bv = self.fa, self.fv
            self.flag = False
            return False
        if self.fa > self.ba * self.amps_ratio and self.fv > self.bv * self.high_ratio:
            self.drift_s += dt_s
        else:
            self.drift_s = max(0.0, self.drift_s - dt_s)
            a_s = 1 - math.exp(-dt_s / self.tau_slow_s)
            self.ba += (self.fa - self.ba) * a_s
            self.bv += (self.fv - self.bv) * a_s
        self.flag = self.drift_s >= self.sustain_s
        return self.flag


def _work(f):
    return math.hypot(f[F_VMID], f[F_VHIGH])


class FaultMatrix:
    def __init__(self):
        self.stall_ratio, self.stall_vib_frac, self.stall_ms = 1.5, 0.35, 2000
        self.dry_amps_frac, self.dry_vib_frac, self.dry_min_high_gap = 0.6, 0.3, 10.0
        self.dry_ms, self.clear_ms = 10000, 3000
        self.wear = WearTracker()
        self.stall = self.dry = False
        self.t = {"stall_on": 0, "stall_off": 0, "dry_on": 0, "dry_off": 0}

    def _step(self, name, cond, dt_ms, need):
        on, off = self.t[name + "_on"], self.t[name + "_off"]
        flag = getattr(self, name)
        if cond:
            on, off = on + dt_ms, 0
            if on >= need:
                flag = True
        else:
            on, off = 0, off + dt_ms
            if off >= self.clear_ms:
                flag = False
        self.t[name + "_on"], self.t[name + "_off"] = on, off
        setattr(self, name, flag)

    def flags(self):
        return ((FLT_MOTOR_STALL_JAM if self.stall else 0) | (FLT_GHOST_ACTIVE_DRY_RUN if self.dry else 0) |
                (FLT_TOOL_BEARING_WEAR if self.wear.flag else 0))

    def update(self, dt_ms, state, masked, active_pct, f, m):
        off, idle, act = m["c"]
        off_work = math.hypot(off["mean"][F_VMID], off["mean"][F_VHIGH])
        idle_work = math.hypot(idle["mean"][F_VMID], idle["mean"][F_VHIGH])
        live = (not masked) and f[F_IRMS] >= m["on_amps"]
        top = max(m["active_amps"], m["idle_amps"])
        quiet = off_work + max(10.0, self.stall_vib_frac * (idle_work - off_work))
        stall = live and f[F_IRMS] >= self.stall_ratio * top and _work(f) <= quiet
        self._step("stall", stall, dt_ms, self.stall_ms)
        hi_gap = act["mean"][F_VHIGH] - idle["mean"][F_VHIGH]
        gate = m["idle_amps"] + self.dry_amps_frac * (m["active_amps"] - m["idle_amps"])
        dry = (live and not self.stall and hi_gap >= self.dry_min_high_gap and
               m["active_amps"] > m["idle_amps"] and gate <= f[F_IRMS] <= self.stall_ratio * top and
               f[F_VHIGH] <= idle["mean"][F_VHIGH] + self.dry_vib_frac * hi_gap)
        self._step("dry", dry, dt_ms, self.dry_ms)
        self.wear.update(dt_ms / 1000.0, state == ACTIVE and not masked and active_pct >= 90.0,
                         f[F_IRMS], f[F_VHIGH])
        return self.flags()


class CtMismatch:
    """Working-level vibration while the current says off: the CT is not on the machine."""

    def __init__(self, need_ms=60000, hold_ms=20000):
        self.need_ms, self.hold_ms = need_ms, hold_ms
        self.shaking, self.since, self.last = False, 0, 0

    def update(self, now_ms, powered, work_mg, m):
        off_w = math.hypot(m["c"][0]["mean"][F_VMID], m["c"][0]["mean"][F_VHIGH])
        idle_w = math.hypot(m["c"][1]["mean"][F_VMID], m["c"][1]["mean"][F_VHIGH])
        level = off_w + max(10.0, 0.5 * (idle_w - off_w))
        if powered:
            self.shaking = False
            return False
        if work_mg >= level:
            if not self.shaking:
                self.since = now_ms
            self.shaking, self.last = True, now_ms
        elif self.shaking and now_ms - self.last > self.hold_ms:
            self.shaking = False
        return self.shaking and now_ms - self.since >= self.need_ms


class StartupForensics:
    """Port of StartupForensics: peak and ramp time of every motor start (200 ms windows)."""

    def __init__(self, settle_ratio=1.15, timeout_ms=15000):
        self.settle_ratio, self.timeout_ms = settle_ratio, timeout_ms
        self.on = self.have_prev = self.capturing = self.last_timed_out = False
        self.calm = 0
        self.t0 = self.calm_start = self.last_ramp_ms = self.starts = 0
        self.peak = self.last_peak = 0.0

    def update(self, now_ms, amps, run_amps, on_amps, off_amps):
        on = amps >= (off_amps if self.on else on_amps)
        done = False
        if on and not self.on and self.have_prev:
            self.capturing, self.t0, self.peak, self.calm = True, now_ms, 0.0, 0
        if not on and self.capturing:
            self.capturing = False
        self.on, self.have_prev = on, True
        if not self.capturing:
            return False
        self.peak = max(self.peak, amps)
        self.calm = self.calm + 1 if amps <= run_amps * self.settle_ratio else 0
        if self.calm == 1:
            self.calm_start = now_ms
        if self.calm >= 2:
            self.last_peak, self.last_ramp_ms, self.last_timed_out, done = self.peak, self.calm_start - self.t0, False, True
        elif now_ms - self.t0 >= self.timeout_ms:
            self.last_peak, self.last_ramp_ms, self.last_timed_out, done = self.peak, self.timeout_ms, True, True
        if done:
            self.capturing = False
            self.starts += 1
        return done


# ---------- HMAC-SHA256 (stdlib hmac; the firmware has its own implementation) ----------

def sign(key, body):
    import hashlib
    import hmac
    return hmac.new(key.encode() if isinstance(key, str) else key, body, hashlib.sha256).hexdigest()
