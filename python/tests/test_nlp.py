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
def test_refine_failure_keeps_native_fallback():
    # constraints_soft_altitude: the native optimum uses slack; the NLP enforces
    # soft constraints as hard and fails, so the native trajectory is returned.
    sc = st.load_scenario(SCENARIOS_DIR / "constraints_soft_altitude.json")
    native = st.optimize(sc)
    res = nlp.refine(sc, native, max_iter=60)
    assert res.outcome != nlp.NlpOutcome.Verified
    assert not res.improved
