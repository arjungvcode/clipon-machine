"""The 12 machine profiles, read from machine_profiles.json (the same file the firmware
header is generated from), and the profile-native KPIs. Standard library only."""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "machine_profiles.json"), encoding="utf-8") as _fh:
    _DOC = json.load(_fh)

GENERIC = _DOC["generic"]
ORDER = [p["id"] for p in _DOC["profiles"]]                 # the 12, in table order
PROFILES = {p["id"]: p for p in [GENERIC] + _DOC["profiles"]}
ISO_LIMITS = _DOC["iso_20816_3_mm_s"]
KPI_KIND = {pid: p["kpi"] for pid, p in PROFILES.items()}


def get(pid):
    return PROFILES.get(pid or "", GENERIC)


def label(profile, state):
    """Display label of a state (LOADED / UNLOADED, ARC_ON / ARC_OFF ...)."""
    return profile["labels"].get(state, state)


def iso_zone(vel_mm_s, group):
    """ISO 20816-3 zone A-D for an RMS velocity, or None when the group is NA."""
    if group not in ISO_LIMITS:
        return None
    b = ISO_LIMITS[group]
    return "A" if vel_mm_s < b[0] else "B" if vel_mm_s < b[1] else "C" if vel_mm_s < b[2] else "D"


def public(p):
    """What the setup wizard shows."""
    keys = ("id", "name", "accel_range_g", "recommended_rb_ohms", "ct_guide", "mounting_guide",
            "idle_grace_s", "cal_step_s", "cal_hint", "cycle_mode", "iso_group", "labels", "rules", "kpi")
    return {k: p[k] for k in keys}


def _pct(x):
    return f"{100 * x:.0f}%" if x is not None else "–"


def kpis(profile, data, currency):
    """Profile-native KPI tiles. data holds this window's sums (see Monitor.machine_kpis).
    Each tile: {"key", "label", "text"} plus a numeric "value" where there is one."""
    kind = profile["kpi"]
    out = []

    def tile(key, lbl, text, value=None, tone=""):
        out.append({"key": key, "label": lbl, "text": text, "value": value, "tone": tone})

    on_s = data["active_s"] + data["idle_s"]
    if kind in ("parts", "heater", "util"):
        if kind != "util" and profile["cycle_mode"] != "NONE":
            unit = "strokes" if profile["cycle_mode"] == "ACCEL_IMPACT" else "parts"
            tile("parts", f"{unit.capitalize()} / shift", f"{data['parts']}", data["parts"])
            avg, gold = data["avg_cycle_s"], data["golden_cycle_s"]
            if avg:
                text = f"{avg:.1f} s"
                tone = ""
                if gold:
                    text += f" vs {gold:.1f} s golden"
                    tone = "warn" if avg > 1.15 * gold else "good"
                tile("cycle", "Cycle time", text, avg, tone)
        tile("oee", "OEE", _pct(data["oee"]), data["oee"])
    if kind == "heater":
        tile("heater", "Idle barrel-heater waste",
             f"{currency}{data['heater_cost']:,.0f} ({data['heater_kwh']:.1f} kWh)", data["heater_cost"],
             "warn" if data["heater_cost"] > 0 else "")
    if kind == "arc":
        pct = data["arc_s"] / on_s if on_s > 0 else None
        tile("arc", "Arc-on time", _pct(pct), pct)
        tile("welds", "Weld count", f"{data['parts']}", data["parts"])
    if kind == "compressor":
        duty = data["active_s"] / on_s if on_s > 0 else None
        tile("duty", "Load / unload duty", f"{_pct(duty)} loaded", duty)
        tile("leak", "Night-time leak cost",
             f"{currency}{data['leak_cost_month']:,.0f} / month", data["leak_cost_month"],
             "warn" if data["leak_cost_month"] > 0 else "good")
    if kind == "loom":
        run_h = data["active_s"] / 3600
        sph = data["parts"] / run_h if run_h > 0.05 else None
        tile("stops", "Stops / hour (CMPX)", f"{sph:.1f}" if sph is not None else "–", sph)
        idle = max(data["idle_s"], 1e-9)
        tile("split", "Setup vs abandoned",
             f"{data['setup_s'] / 60:.0f} min setup · {data['abandoned_s'] / 60:.0f} min abandoned",
             data["abandoned_s"] / idle, "warn" if data["abandoned_s"] > data["setup_s"] else "")
    zone = iso_zone(data["vel_mm_s"], profile["iso_group"]) if data["vel_mm_s"] else None
    if zone and (kind == "iso" or profile["iso_group"] != "NA"):
        tile("iso", "ISO 20816-3", f"Zone {zone} · {data['vel_mm_s']:.1f} mm/s RMS", data["vel_mm_s"],
             {"A": "good", "B": "good", "C": "warn", "D": "bad"}[zone])
    if kind == "iso":
        duty = data["active_s"] / on_s if on_s > 0 else None
        tile("run", "Running", _pct(duty), duty)
    return out
