"""Probe NLP start points not covered by the scenario matrix (start_time along the native optimum)."""
import json, math, sys, time, warnings
from pathlib import Path

import strangetide as st
from strangetide import nlp

warnings.simplefilter("ignore", nlp.ExperimentalWarning)
REPO = Path(sys.argv[1])
OUT = Path(sys.argv[2])
SC = REPO / "data" / "scenarios"


def events(tr):
    return [(e.t, e.kind, e.detail) for e in tr.events]


def first(evs, kind, prefix, after=0.0):
    for t, k, d in evs:
        if k == kind and d.startswith(prefix) and t > after:
            return t
    return math.nan


def t_at_hp(tr, hp_ft, descending=True, after=0.0):
    pa, t = tr.pressure_altitude, tr.t
    for i in range(1, len(t)):
        if t[i] <= after:
            continue
        a, b = pa[i - 1] / 0.3048, pa[i] / 0.3048
        if (descending and a >= hp_ft > b) or (not descending and a <= hp_ft < b):
            return float(t[i])
    return math.nan


rows = []


def probe(scen, label, pick):
    sc = st.load_scenario(SC / f"{scen}.json")
    native = st.optimize(sc)
    dense = st.simulate(sc.problem, native.best, _dense(sc))
    ev = events(dense)
    t0 = pick(dense, ev)
    rec = {"scenario": scen, "case": label, "start_time": t0}
    if not math.isfinite(t0):
        rec.update(outcome="n/a", reason="start point not found on the native trajectory")
    else:
        i = min(range(len(dense.t)), key=lambda k: abs(dense.t[k] - t0))
        rec.update(hp_ft=round(dense.pressure_altitude[i] / 0.3048), cas_kt=round(dense.cas[i] / 0.514444, 1),
                   flap=float(dense.flap[i]), mode=str(dense.mode[i]).split(".")[-1])
        w = time.time()
        try:
            r = nlp.refine(sc, native, start_time=t0, refine_rounds=1, max_wall_time=150)
            rec.update(outcome=str(r.outcome).split(".")[-1], improved=r.improved, fallback=r.fallback,
                       reason=r.reason[:240], iters=r.stats.iterations, status=r.stats.status,
                       fuel_native=native.trajectory.fuel_used, fuel_result=r.trajectory.fuel_used)
        except Exception as exc:  # noqa: BLE001
            rec.update(outcome="exception", reason=f"{type(exc).__name__}: {exc}"[:240])
        rec["wall_s"] = round(time.time() - w, 1)
    rows.append(rec)
    print(json.dumps(rec), flush=True)


def _dense(sc):
    s = sc.optimizer.rollout
    s.record_samples = True
    s.sample_interval = 1.0
    return s


tod = lambda tr, ev: first(ev, "phase", "top of descent")
cases = [
    ("sid_vvts_xoba1p", "mid-climb (60 s after lift-off)", lambda tr, ev: 60.0),
    ("legs_inline_friendly", "mid-climb (120 s)", lambda tr, ev: 120.0),
    ("partial_climb", "mid-climb (FL200 climbing)", lambda tr, ev: t_at_hp(tr, 20000, descending=False)),
    ("vvts_n500_baom1s", "mid-descent (TOD + 120 s)", lambda tr, ev: tod(tr, ev) + 120.0),
    ("vvts_n500_baom1s", "exactly at TOD", lambda tr, ev: tod(tr, ev)),
    ("vvts_n500_baom1s", "below 10,000 ft, clean", lambda tr, ev: t_at_hp(tr, 9000, after=tod(tr, ev))),
    ("vvts_n500_baom1s", "mid-approach (10 s after first config step)",
     lambda tr, ev: first(ev, "config", "", after=tod(tr, ev)) + 10.0),
    ("partial_hold", "inside the hold (first passage + 60 s)",
     lambda tr, ev: first(ev, "hold", "") + 60.0),
    ("constraints_forms", "mid-cruise (600 s)", lambda tr, ev: 600.0),
]
OUT.mkdir(parents=True, exist_ok=True)
for c in cases:
    probe(*c)
(OUT / "probe_results.json").write_text(json.dumps(rows, indent=1))
