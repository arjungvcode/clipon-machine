"""Synthetic physics for the 12 machine profiles. [SIMULATED]

Each generator returns what the monitor would see, per second: the current RMS (A) and the
accelerometer RMS in mg per band, plus the events that really happened (strokes, arcs, beads,
platen moves). The tests in test_profiles_sim.py check that the signals carry the behaviour
the profile is built to detect. Standard library only.
"""
import json
import math
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "..", "server", "machine_profiles.json"), encoding="utf-8") as _fh:
    PROFILE_DOC = json.load(_fh)
PROFILES = {p["id"]: p for p in PROFILE_DOC["profiles"]}


class Second:
    """One simulated second."""
    __slots__ = ("t", "amps", "low", "mid", "high", "strokes", "arc", "platen", "heater_on", "leak")

    def __init__(self, t, amps, low=0.0, mid=0.0, high=0.0, strokes=0, arc=False,
                 platen=False, heater_on=False, leak=False):
        self.t, self.amps, self.low, self.mid, self.high = t, amps, low, mid, high
        self.strokes, self.arc, self.platen, self.heater_on, self.leak = strokes, arc, platen, heater_on, leak


def _noise(rng, sigma):
    return rng.gauss(0.0, sigma) if sigma > 0 else 0.0


def generate(pid, seconds, *, seed=1, schedule=None):
    """Yield Second records for profile pid. schedule: optional dict of overrides, e.g.
    {"night_leak": True, "cavitating_from": 300}."""
    rng = random.Random(seed)
    sched = schedule or {}
    gen = _GENERATORS[pid]
    for t in range(seconds):
        yield gen(t, rng, sched)


# ---------- per-machine models ----------

def _cnc(t, rng, s, cycle, cut, idle_a, work_a, idle_mg, work_mg):
    phase = t % cycle
    cutting = phase < cut
    amps = (work_a if cutting else idle_a) + _noise(rng, 0.15)
    mid = (work_mg if cutting else idle_mg) * (1 + _noise(rng, 0.03))
    return Second(t, max(amps, 0), mid=mid * 0.9, high=mid * 0.4, arc=cutting)


def _cnc_lathe(t, rng, s):
    return _cnc(t, rng, s, 30, 22, 3.5, 6.5, 28, 240)


def _cnc_vmc(t, rng, s):
    return _cnc(t, rng, s, 45, 36, 6.0, 11.0, 55, 160)


def _manual(t, rng, s):
    cutting = (t // 120) % 2 == 0 and rng.random() < 0.8
    return Second(t, (4.0 if cutting else 1.6) + _noise(rng, 0.1), mid=(90 if cutting else 20), high=(40 if cutting else 8))


def _press(t, rng, s):
    """Mechanical flywheel press. Current is flat (the flywheel keeps it turning); each stroke
    is a sharp peak in the accelerometer. Strokes at spm strokes per minute, with a
    neighbour's press shaking the floor every 2.3 s. Several strokes can fall in one second
    at high speed, so the count is the number of stroke instants inside [t, t+1)."""
    spm = s.get("spm", 60)
    period = 60.0 / spm
    n = sum(1 for k in range(int(t / period), int((t + 1) / period) + 2)
            if t <= k * period < t + 1 and k > 0)
    shock = (t % 2.3) < 0.4 and s.get("neighbour_mg", 0) > 0
    mid = 30 + _noise(rng, 3)
    high = 25 + _noise(rng, 2) + (900 * min(n, 1))
    low = s.get("neighbour_mg", 0) if shock else 0.0
    return Second(t, 8.0 + _noise(rng, 0.05), low=low, mid=mid, high=high, strokes=n)


def _hydraulic(t, rng, s):
    pressing = (t % 40) < 14
    amps = (9.0 if pressing else 4.0) + _noise(rng, 0.1)
    return Second(t, amps, mid=(120 if pressing else 25), high=(60 if pressing else 10))


def _molder(t, rng, s):
    """Barrel heaters (18 A, 20 s on in every 50 s) plus the hydraulic pump. A platen
    movement (open, eject, close) happens every 30 s only while producing."""
    producing = s.get("producing", True)
    heater = (t % 50) < 20
    cyc = t % 30
    platen = producing and cyc < 3
    inject = producing and 3 <= cyc < 9
    amps = 6.0 + (18.0 if heater else 0) + (8.0 if inject else 0) + (3.0 if platen else 0) + _noise(rng, 0.1)
    high = 40 + (300 if platen else 0)
    mid = 20 + (300 if platen else 0) + (40 if inject else 0)
    return Second(t, amps, mid=mid, high=high, platen=platen, heater_on=heater)


def _welder(t, rng, s):
    """Mains current of a MIG welder: 2.5 A idle, 42 A while the arc burns. Beads of 1.5-8 s,
    gaps of 1-7 s. Starts at second 10; no accelerometer signal is used."""
    if t < 10:
        return Second(t, 0.0)
    beads = s.get("beads")
    if beads is None:
        r = random.Random(77)
        beads, t0 = [], 15
        while t0 < 200:
            ln = 1.5 + 7.0 * r.random()
            beads.append((t0, t0 + ln))
            t0 += ln + 1.0 + 6.0 * r.random()
        s["beads"] = beads
    arc = any(a <= t < b for a, b in beads)
    return Second(t, (42.0 if arc else 2.5) + _noise(rng, 0.2), arc=arc)


def _compressor(t, rng, s):
    """Screw compressor. Loaded 60% of the day, unloaded (motor still turning, ~30% current)
    otherwise. With night_leak, a leaking hose keeps it loaded from 22:00 to 06:00."""
    night = s.get("night_leak", False) and (t // 3600) % 24 in range(22, 24)
    loaded = night or (t % 300) < 180
    amps = (30.0 if loaded else 9.0) + _noise(rng, 0.2)
    return Second(t, amps, mid=(80 if loaded else 30), high=(40 if loaded else 12), leak=night and loaded)


def _bandsaw(t, rng, s):
    cutting = (t % 60) < 35
    return Second(t, (6.2 if cutting else 4.1) + _noise(rng, 0.1), mid=(150 if cutting else 30), high=(70 if cutting else 12))


def _loom(t, rng, s):
    """Power loom: one beat-up per second when weaving, with rare stops that the rhythm
    tick must see (no beat for a while)."""
    weaving = not (s.get("stopped_from", 1e12) <= t < s.get("stopped_until", 0))
    beat = weaving and (t % 1) < 0.5
    amps = (2.2 if weaving else 0.4) + _noise(rng, 0.05)
    high = (60 if beat else 15) if weaving else 4
    return Second(t, amps, mid=(120 if beat else 25), high=high, strokes=1 if beat else 0)


def _pump(t, rng, s):
    """Centrifugal pump at 49 Hz. Cavitation (starved suction) drops the current by ~35% and
    raises broadband high-band vibration by ~3x from cavitating_from onward."""
    cav_from = s.get("cavitating_from", 1e12)
    cav = t >= cav_from
    amps = (6.5 if cav else 10.0) + _noise(rng, 0.1)
    vel_mg = 60.0
    high = (180.0 if cav else 60.0) + _noise(rng, 4)
    return Second(t, amps, mid=vel_mg + _noise(rng, 2), high=high)


def _conveyor(t, rng, s):
    running = (t % 120) < 90
    amps = (3.4 if running else 1.2) + _noise(rng, 0.08)
    return Second(t, amps, mid=(70 if running else 15), high=(30 if running else 6))


_GENERATORS = {
    "CNC_LATHE": _cnc_lathe,
    "CNC_VMC": _cnc_vmc,
    "MANUAL_LATHE_MILL": _manual,
    "MECHANICAL_PUNCH_PRESS": _press,
    "HYDRAULIC_PRESS": _hydraulic,
    "INJECTION_MOLDER": _molder,
    "WELDER_ARC_MIG_TIG": _welder,
    "AIR_COMPRESSOR": _compressor,
    "BANDSAW_GRINDER": _bandsaw,
    "POWER_LOOM": _loom,
    "PUMP_BLOWER": _pump,
    "PACKAGING_CONVEYOR": _conveyor,
}
assert set(_GENERATORS) == {p["id"] for p in PROFILE_DOC["profiles"]}, "generator per profile"


def vibration_work_mg(sec):
    """Working vibration of one second, the same measure the firmware uses."""
    return math.hypot(sec.mid, sec.high)


def velocity_mm_s(a_mg, f_hz):
    """ISO 20816-3 RMS velocity of an acceleration of a_mg RMS at f_hz."""
    return (a_mg * 9.80665) / (2 * math.pi * f_hz) if f_hz > 0 else 0.0
