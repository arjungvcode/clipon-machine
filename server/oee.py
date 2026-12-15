"""OEE, micro-stop and energy arithmetic. Pure functions on plain dicts, no database,
so every formula has a unit test (test_oee.py). Standard library only."""

MICRO_S = 120      # stops shorter than this are micro-stops
MINOR_S = 900      # 2-15 minutes are minor, longer are major
MIN_STOP_S = 10    # shorter dips are a part swap, not a stop
CATEGORIES = ("Micro", "Minor", "Major")


def stop_category(seconds):
    return "Micro" if seconds < MICRO_S else "Minor" if seconds <= MINOR_S else "Major"


def find_stops(rows, min_s=MIN_STOP_S):
    """Stops from consecutive readings of one machine (oldest first, paid time only).

    A reading adds its idle_s + off_s to the stop in progress. A reading in which the
    machine produced at least as long as it stood ends the stop (the standing part
    of that reading still counts). A gap in the data ends it too. Returns a list of
    {"start", "seconds", "category", "open"}; "open" is true for a stop still going on.
    """
    stops, cur = [], None
    for r in rows:
        total = r["off_s"] + r["idle_s"] + r["active_s"] + r["fault_s"] + (r.get("detached_s") or 0)
        stopped = r["idle_s"] + r["off_s"]
        begin = r["ts"] - total
        if cur and begin - cur["end"] > 120:      # data gap: what happened in it is unknown
            stops.append(cur)
            cur = None
        if stopped > 0:
            if cur is None:
                cur = {"start": begin, "seconds": 0.0, "end": r["ts"]}
            cur["seconds"] += stopped
            cur["end"] = r["ts"]
        if r["active_s"] >= stopped and cur:
            stops.append(cur)
            cur = None
    out = [dict(s, open=False) for s in stops]
    if cur:
        out.append(dict(cur, open=True))
    res = []
    for s in out:
        if s["seconds"] >= min_s:
            res.append({"start": s["start"], "seconds": s["seconds"],
                        "category": stop_category(s["seconds"]), "open": s["open"]})
    return res


def stop_summary(stops):
    out = {c: {"count": 0, "seconds": 0.0} for c in CATEGORIES}
    for s in stops:
        out[s["category"]]["count"] += 1
        out[s["category"]]["seconds"] += s["seconds"]
    return out


def oee_figures(planned_s, run_s, parts, target_cycle_s=0.0, good_parts=None):
    """Availability x Performance x Quality.

    planned_s: paid time the machine was observed. run_s: time in ACTIVE.
    Performance compares the ideal time for the parts made (target_cycle_s x parts)
    with the running time; it is capped at 100% and left out (None) when no target is
    configured or no part was counted. Quality needs good_parts; with none it is 100%
    and reported as not measured. oee is a fraction 0-1.
    """
    a = run_s / planned_s if planned_s > 0 else None
    p = None
    if target_cycle_s > 0 and parts > 0 and run_s > 0:
        p = min(1.0, target_cycle_s * parts / run_s)
    q = None
    if good_parts is not None and parts > 0:
        q = min(1.0, good_parts / parts)
    oee = None
    if a is not None:
        oee = a * (p if p is not None else 1.0) * (q if q is not None else 1.0)
    return {"availability": a, "performance": p, "quality": q, "oee": oee,
            "basis": ("availability only" if p is None else
                      "availability x performance (quality not measured)" if q is None else
                      "availability x performance x quality")}


def avg_cycle_s(run_s, parts):
    return run_s / parts if parts > 0 else None


# ---------- energy ----------

def kw_of(active_wh, idle_wh, active_s, idle_s):
    """Average electrical power over the time the machine was on, kW (None if not on)."""
    on = active_s + idle_s
    return (active_wh + idle_wh) * 3600 / on / 1000 if on > 0 else None


def energy_figures(rows, tariff):
    """rows: readings with active_wh, idle_wh, idle_s, abandoned_s, active_s (paid time only)."""
    wa = sum(r["active_wh"] for r in rows)
    wi = sum(r["idle_wh"] for r in rows)
    unattended = sum(r["idle_wh"] * min(1.0, (r.get("abandoned_s") or 0) / r["idle_s"])
                     for r in rows if r["idle_s"] > 0)
    peak = max([k for k in (kw_of(r["active_wh"], r["idle_wh"], r["active_s"], r["idle_s"])
                            for r in rows) if k is not None] or [0.0])
    ka, ki = wa / 1000, wi / 1000
    return {"kwh_active": ka, "kwh_idle": ki, "kwh_total": ka + ki,
            "cost_active": ka * tariff, "cost_idle": ki * tariff, "cost_total": (ka + ki) * tariff,
            "idle_share": ki / (ka + ki) if ka + ki > 0 else 0.0,
            "kwh_unattended": unattended / 1000, "cost_unattended": unattended / 1000 * tariff,
            "peak_kw": peak}


# ---------- escalation ----------

DEFAULT_LADDER = (
    {"after_min": 5, "role": "dashboard"},
    {"after_min": 15, "role": "supervisor"},
    {"after_min": 30, "role": "manager"},
)


def ladder_level(ladder, idle_s):
    """How many rungs of the ladder an idle stop of idle_s seconds has reached (0 = none)."""
    return sum(1 for rung in ladder if idle_s >= rung["after_min"] * 60)
