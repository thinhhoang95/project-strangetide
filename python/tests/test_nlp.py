"""strangetide.nlp: the experimental NLP entry point, in builds with and without it."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

import strangetide as st
from strangetide import nlp

REPO_ROOT = Path(os.environ.get("STRANGETIDE_SOURCE_DIR", Path(__file__).resolve().parents[2]))
SCENARIOS_DIR = REPO_ROOT / "data" / "scenarios"

needs_nlp = pytest.mark.skipif(not nlp.available(), reason="built without the experimental NLP")
# Long solves: only with STRANGETIDE_NLP_SLOW_TESTS=1 (set by -DSTRANGETIDE_NLP_SLOW_TESTS=ON).
slow = pytest.mark.skipif(os.environ.get("STRANGETIDE_NLP_SLOW_TESTS") != "1", reason="slow NLP test (STRANGETIDE_NLP_SLOW_TESTS=1)")


@pytest.mark.skipif(nlp.available(), reason="this build has the NLP")
def test_not_built_raises_clear_error():
    assert st._core.nlp_available is False
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_forms.json")
    with pytest.raises(nlp.NlpNotBuiltError, match="STRANGETIDE_EXPERIMENTAL_NLP"):
        nlp.refine(sc, None)
    with pytest.raises(nlp.NlpNotBuiltError):
        nlp.RefineOptions()


@needs_nlp
def test_refine_verified_beats_native():
    # constraints_forms: verified in the scenario-matrix batch (about 45 s).
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_forms.json")
    native = st.optimize(sc)
    with pytest.warns(nlp.ExperimentalWarning):
        res = nlp.refine(sc, native, refine_rounds=1)
    assert res.outcome == nlp.NlpOutcome.Verified, res.reason
    assert res.replay_accepted and res.max_crossing_time_error <= 1.0
    assert res.improved and not res.fallback
    assert res.trajectory.fuel_used < native.trajectory.fuel_used
    assert res.stats.iterations > 0 and res.wall_time > 0


@needs_nlp
def test_refine_keeps_native_fallback_when_not_better():
    # constraints_soft_rta (both use slack on the RTA): the NLP is replay-verified
    # but its penalized objective does not beat the native one, so the native
    # trajectory is kept (output/2026-11-28_1414_nlp_matrix_fixes).
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_soft_rta.json")
    native = st.optimize(sc)
    res = nlp.refine(sc, native, refine_rounds=1)
    assert res.replay_accepted, res.reason
    assert res.fallback and not res.improved
    assert res.trajectory.fuel_used == native.trajectory.fuel_used


@needs_nlp
@slow
def test_refine_from_mid_climb_start():
    # partial_climb climbs from 5,000 ft to FL350 (cruise capture near t = 1,144 s):
    # a start at t = 300 s is mid-climb, solved with the climb phase.
    sc = st.load_scenario(SCENARIOS_DIR / "partial_climb.json")
    native = st.optimize(sc)
    res = nlp.refine(sc, native, start_time=300.0, refine_rounds=1)
    assert res.outcome == nlp.NlpOutcome.Verified, res.reason
    assert res.replay_accepted and res.max_crossing_time_error <= 1.0


@needs_nlp
def test_unsupported_start_fails_fast_with_native_fallback():
    # A start past the gate cannot be represented: rejected before any Ipopt
    # solve, with the reason and the native trajectory as the fallback.
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_forms.json")
    native = st.optimize(sc)
    res = nlp.refine(sc, native, start_time=native.trajectory.t_end + 60.0)
    assert res.outcome == nlp.NlpOutcome.Unsupported
    assert res.wall_time < 1.0 and res.stats.iterations == 0
    assert "gate" in res.reason
    assert res.fallback and res.trajectory.fuel_used == native.trajectory.fuel_used
