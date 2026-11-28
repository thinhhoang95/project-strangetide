"""Review-3 rerun against the recorded batches.

python -I output/2026-11-28_0800_vnav_review3/compare.py
vnav/<scenario>/{path,speed} against 2026-11-28_0515_vnav_path/<scenario>/{path,speed}
(metrics from that batch's compare.py), and warm/<case>/run.log against
2026-11-28_0541_warm_start/<case>/run.log (one line per plan).
"""
import importlib.util
import os
import re
import sys

sys.dont_write_bytecode = True  # importing the 0515 compare.py must not leave a __pycache__
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)
VNAV = os.path.join(OUT, "2026-11-28_0515_vnav_path")
WARM = os.path.join(OUT, "2026-11-28_0541_warm_start")
spec = importlib.util.spec_from_file_location("vnav_compare", os.path.join(VNAV, "compare.py"))
vc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vc)

CACHE = re.compile(r"prefix cache: (\d+) resumed, (\d+) repeated, (\d+) from the start, (\d+) % of simulated time skipped")


def cache(folder):
    p = os.path.join(folder, "run.log")
    if not os.path.exists(p):
        return None
    m = CACHE.search(open(p, encoding="utf-8", errors="replace").read())
    return f"{m.group(1)}/{m.group(3)}/{m.group(4)} %" if m else "-"


def f(v, fmt="{:.1f}"):
    return "-" if v is None else fmt.format(v)


def vnav_table():
    rows = ["| scenario | run | outcome | fuel kg | time min | TOD NM | decel NM | max dev ft | rollouts | "
            "prefix resumed/start/skipped | solve s |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in vc.SCENARIOS:
        for r in ("path", "speed"):
            for label, root in (("0515", VNAV), ("now", os.path.join(HERE, "vnav"))):
                folder = os.path.join(root, s, r)
                m = vc.run_metrics(folder)
                if not m:
                    continue
                rows.append(f"| {s} | {r} {label} | {m['outcome']} | {f(m.get('fuel'))} | {f(m.get('time_min'), '{:.2f}')} | "
                            f"{f(m.get('tod_nm'))} | {f(m.get('decel_nm'))} | {f(m.get('max_dev_ft'), '{:.0f}')} | "
                            f"{m.get('rollouts', '-')} | {cache(folder)} | {f(m.get('solve_s'), '{:.2f}')} |")
            unable = {lbl: vc.run_metrics(os.path.join(root, s, r)) for lbl, root in (("0515", VNAV), ("now", os.path.join(HERE, "vnav")))}
            for lbl, m in unable.items():
                if m and m.get("unable"):
                    rows.append(f"|  | {r} {lbl} | {'; '.join(m['unable'])} |  |  |  |  |  |  |  |  |")
    return "\n".join(rows)


PLAN = re.compile(r"^\s+(previous plan \(cold\)|re-plan, cold|re-plan, warm)\s+(\S+)\s+fuel\s+([\d.]+) kg\s+ETA \+ ([\d.]+) s\s+"
                  r"rollouts\s+(\d+) \(local\s+(\d+)\)\s+wall\s+([\d.]+) s", re.M)
PROFILE = re.compile(r"^\s+(FL\d+ M[\d.]+, .*)$", re.M)


def warm_table():
    rows = ["| case | plan | run | outcome | fuel kg | ETA s | rollouts (local) | wall s | profile |",
            "|---|---|---|---|---|---|---|---|---|"]
    for case in sorted(os.listdir(os.path.join(HERE, "warm"))):
        for label, root in (("0541", WARM), ("now", os.path.join(HERE, "warm"))):
            p = os.path.join(root, case, "run.log")
            if not os.path.exists(p):
                continue
            log = open(p, encoding="utf-8-sig", errors="replace").read()
            plans = PLAN.findall(log)
            profiles = PROFILE.findall(log)
            for i, (name, outcome, fuel, eta, ro, local, wall) in enumerate(plans):
                prof = profiles[i] if i < len(profiles) else ""
                rows.append(f"| {case} | {name} | {label} | {outcome} | {fuel} | {eta} | {ro} ({local}) | {wall} | {prof} |")
    return "\n".join(rows)


if __name__ == "__main__":
    print("## VNAV batch (0515) rerun\n")
    print(vnav_table())
    print("\n## Warm-start batch (0541) rerun\n")
    print(warm_table())
