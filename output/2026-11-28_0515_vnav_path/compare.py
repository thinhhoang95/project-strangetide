"""Path vs speed descent: metrics from each run folder of this batch.

python -I output/2026-11-28_0515_vnav_path/compare.py [scenario ...]
Reads <scenario>/<run>/{run.log, optimized.json, optimized.csv} for run in
path, speed, speed_base and prints one markdown table per scenario plus the
flown vertical path (path mode).
"""
import csv
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = ["path", "speed", "speed_base"]
SCENARIOS = ["sgn_han_b738", "partial_descent", "partial_hold", "partial_climb", "partial_two_points",
             "constraints_forms", "constraints_soft_rta", "constraints_soft_altitude"]


def run_metrics(folder):
    m = {}
    log_path = os.path.join(folder, "run.log")
    if not os.path.exists(log_path):
        return None
    log = open(log_path, encoding="utf-8", errors="replace").read()
    o = re.search(r"^outcome: (\S+)", log, re.M)
    m["outcome"] = o.group(1) if o else "?"
    r = re.search(r"rollouts (\d+), replays (\d+), wall ([\d.]+) s", log)
    if r:
        m["rollouts"], m["replays"], m["solve_s"] = int(r.group(1)), int(r.group(2)), float(r.group(3))
    u = re.findall(r"^\s+(UNABLE [^\n]+)$", log, re.M)
    m["unable"] = sorted(set(u))
    a = re.search(r"^accepted: (.+)$", log, re.M)
    m["accepted"] = a.group(1).strip() if a else ""
    jpath = os.path.join(folder, "optimized.json")
    if not os.path.exists(jpath):
        return m
    j = json.load(open(jpath, encoding="utf-8"))
    m["fuel"] = j["fuel_used_kg"]
    m["time_min"] = j["elapsed_s"] / 60.0
    m["objective"] = j["objective"]["total"]
    end_nm = j["crossings"][-1]["station_nm"]
    tod = next((e for e in j["events"] if e["kind"] == "phase" and e["detail"].startswith("top of descent")), None)
    dec = next((e for e in j["events"] if e["kind"] == "phase" and e["detail"].startswith("deceleration onset")), None)
    m["tod_nm"] = end_nm - tod["station_nm"] if tod else None
    m["decel_nm"] = end_nm - dec["station_nm"] if dec else None
    m["drag_events"] = sum(1 for e in j["events"] if e["kind"] == "drag" and e["detail"].startswith("DRAG REQUIRED"))
    dev = next((x for x in j["margins"] if x["id"] == "vnav.path_deviation"), None)
    m["max_dev_ft"] = 200.0 - dev["margin"] if dev else None
    # Speedbrake: integral of the deployed fraction (samples are forced at every event,
    # so the piecewise-linear actuator travel is resolved), and descent fuel.
    rows = list(csv.DictReader(open(os.path.join(folder, "optimized.csv"), encoding="utf-8")))
    sb = 0.0
    for p, q in zip(rows, rows[1:]):
        sb += 0.5 * (float(p["speedbrake"]) + float(q["speedbrake"])) * (float(q["t_s"]) - float(p["t_s"]))
    m["sb_s"] = sb
    if tod:
        before = [r for r in rows if float(r["t_s"]) <= tod["t_s"] + 1e-6]
        m["descent_fuel"] = float(rows[-1]["fuel_used_kg"]) - float(before[-1]["fuel_used_kg"]) if before else None
    m["path"] = j.get("vertical_path")
    return m


def fmt(v, f="{:.1f}"):
    return "-" if v is None else f.format(v)


def table(name):
    ms = {r: run_metrics(os.path.join(HERE, name, r)) for r in RUNS}
    out = [f"### {name}", "",
           "| run | outcome | fuel kg | time min | TOD NM | decel NM | descent fuel kg | max path dev ft | DRAG REQUIRED | speedbrake s | rollouts | solve s |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in RUNS:
        m = ms[r]
        if not m:
            continue
        out.append(f"| {r} | {m['outcome']} | {fmt(m.get('fuel'))} | {fmt(m.get('time_min'), '{:.2f}')} | "
                   f"{fmt(m.get('tod_nm'))} | {fmt(m.get('decel_nm'))} | {fmt(m.get('descent_fuel'))} | "
                   f"{fmt(m.get('max_dev_ft'), '{:.0f}')} | {m.get('drag_events', '-')} | {fmt(m.get('sb_s'), '{:.0f}')} | "
                   f"{m.get('rollouts', '-')} | {fmt(m.get('solve_s'), '{:.2f}')} |")
    for r in RUNS:
        m = ms[r]
        if m and m.get("accepted"):
            out.append(f"\n- {r}: {m['accepted']}" + (f"; {', '.join(m['unable'])}" if m["unable"] else ""))
    p = ms["path"] and ms["path"].get("path")
    if p:
        out += ["", f"Flown vertical path ({p['reason']}, {p['builds']} builds), pressure altitude:", "",
                "| segment | from NM | to NM | from ft | to ft | angle deg | geo deg | CAS kt |", "|---|---|---|---|---|---|---|---|"]
        for s in p["segments"]:
            out.append(f"| {s['kind']} | {s['from_nm_to_go']:.1f} | {s['to_nm_to_go']:.1f} | {s['from_pressure_altitude_ft']:.0f} | "
                       f"{s['to_pressure_altitude_ft']:.0f} | {s['angle_deg']:.2f} | {s['geometric_angle_deg']:.2f} | "
                       f"{s['cas_from_kt']:.0f}-{s['cas_to_kt']:.0f} |")
        pins = [f"{c['fix']} {c['path_pressure_altitude_ft']:.0f} ft ({c['published']})" for c in p["constraints"] if c["pinned"]]
        if pins:
            out.append("\nPinned restrictions: " + "; ".join(pins) + ".")
        if p["notes"]:
            out.append("\nBuilder notes: " + "; ".join(p["notes"]) + ".")
    return "\n".join(out) + "\n"


if __name__ == "__main__":
    names = sys.argv[1:] or SCENARIOS
    for n in names:
        print(table(n))
