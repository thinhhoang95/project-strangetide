"""Batch execution, GIL-free thread-pool determinism, and summary-only mode tests."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

import strangetide as st

REPO_ROOT = Path(os.environ.get("STRANGETIDE_SOURCE_DIR", Path(__file__).resolve().parents[2]))
SCENARIOS_DIR = REPO_ROOT / "data" / "scenarios"


def _make_shared_problem_sweep():
    sc = st.make_first_build_scenario(40.0)
    prob = sc.problem  # Single shared immutable Problem across all jobs
    jobs = []
    for mach in (0.75, 0.77, 0.79, 0.80):
        for tod_shift_nm in (-10.0, 0.0, 10.0):
            prof = sc.baseline.copy()
            prof.cruise_mach = mach
            prof.descent_mach = mach
            prof.tod_station = sc.baseline.tod_station + tod_shift_nm * st.units.nm
            jobs.append((prob, prof))
    return sc, jobs


def test_simulate_many_threads_1_vs_4_identical():
    sc, jobs = _make_shared_problem_sweep()
    settings = sc.optimizer.rollout.copy()
    settings.record_samples = True

    res_1 = st.simulate_many(jobs, settings=settings, threads=1)
    res_4 = st.simulate_many(jobs, settings=settings, threads=4)

    assert len(res_1) == len(jobs)
    assert len(res_4) == len(jobs)

    for a, b in zip(res_1, res_4):
        assert a.status == b.status
        assert a.feasible == b.feasible
        assert a.all_met == b.all_met
        assert a.fuel_used == b.fuel_used
        assert a.t_end == b.t_end
        assert a.objective == b.objective
        assert a.steps == b.steps
        assert a.rhs_evaluations == b.rhs_evaluations
        assert np.array_equal(a.t, b.t)
        assert np.array_equal(a.lat_deg, b.lat_deg)
        assert np.array_equal(a.lon_deg, b.lon_deg)
        assert np.array_equal(a.pressure_altitude, b.pressure_altitude)
        assert np.array_equal(a.mass, b.mass)
        assert len(a.crossings) == len(b.crossings)
        for ca, cb in zip(a.crossings, b.crossings):
            assert ca.fix == cb.fix
            assert ca.t == cb.t


def test_simulate_many_summary_only_matches_full():
    sc, jobs = _make_shared_problem_sweep()
    settings = sc.optimizer.rollout.copy()
    settings.record_samples = True

    full = st.simulate_many(jobs, settings=settings, threads=1, summary_only=False)
    sum_1 = st.simulate_many(jobs, settings=settings, threads=1, summary_only=True)
    sum_4 = st.simulate_many(jobs, settings=settings, threads=4, summary_only=True)

    assert len(sum_1) == len(jobs)
    for f, s1, s4 in zip(full, sum_1, sum_4):
        assert isinstance(s1, st.TrajectorySummary)
        assert s1.status == s4.status == f.status
        assert s1.feasible == s4.feasible == f.feasible
        assert s1.all_met == s4.all_met == f.all_met
        assert s1.fuel_used == s4.fuel_used == f.fuel_used
        assert s1.t_end == s4.t_end == f.t_end
        assert s1.objective == s4.objective == f.objective
        assert s1.steps == s4.steps == f.steps
        wm_f = f.worst_margin
        assert (s1.worst_margin is None) == (wm_f is None)
        if wm_f is not None:
            assert s1.worst_margin.id == s4.worst_margin.id == wm_f.id
            assert s1.worst_margin.margin == s4.worst_margin.margin == wm_f.margin


def test_optimize_many_threads_1_vs_4_identical():
    scenarios = [
        st.load_scenario(SCENARIOS_DIR / "partial_descent.json"),
        st.load_scenario(SCENARIOS_DIR / "partial_climb.json"),
        st.load_scenario(SCENARIOS_DIR / "partial_two_points.json"),
        st.make_first_build_scenario(40.0),
    ]
    jobs = [(sc.problem, sc.baseline, sc.optimizer) for sc in scenarios]

    r1 = st.optimize_many(jobs, threads=1, summary_only=False)
    r4 = st.optimize_many(jobs, threads=4, summary_only=False)
    s4 = st.optimize_many(jobs, threads=4, summary_only=True)

    assert len(r1) == len(jobs)
    for a, b, s in zip(r1, r4, s4):
        assert isinstance(s, st.OptimizationSummary)
        assert a.outcome == b.outcome == s.outcome
        assert a.best.cruise_mach == b.best.cruise_mach == s.best.cruise_mach
        assert a.best.tod_station == b.best.tod_station == s.best.tod_station
        assert a.best.decel_station == b.best.decel_station == s.best.decel_station
        assert a.best.config_sequence == b.best.config_sequence == s.best.config_sequence
        assert a.trajectory.fuel_used == b.trajectory.fuel_used == s.fuel_used
        assert a.trajectory.t_end == b.trajectory.t_end == s.t_end
        assert a.replay_accepted == b.replay_accepted == s.replay_accepted
        if np.isfinite(a.replay_objective):
            assert a.replay_objective == b.replay_objective == s.replay_objective
