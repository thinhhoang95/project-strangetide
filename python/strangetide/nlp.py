"""EXPERIMENTAL, unsupported: the sparse multiphase NLP (CasADi/Ipopt).

The NLP refines a native optimization result; the native trajectory is kept
unless a replay-verified NLP trajectory beats it over the same flight. On the
13 bundled scenarios it is accepted on 4 and falls back on the rest
(output/2026-11-28_1200_nlp_scenario_matrix), and it takes tens of seconds to
minutes per solve, so treat it as a research tool.

It exists only in builds configured with ``-DSTRANGETIDE_EXPERIMENTAL_NLP=ON
-DSTRANGETIDE_WITH_CASADI=ON -DSTRANGETIDE_BUILD_PYTHON=ON`` (on Windows a
MinGW g++ build, with the CasADi wheel's directory on PATH at run time).
Otherwise :func:`available` is ``False`` and :func:`refine` raises
:class:`NlpNotBuiltError`.

    import strangetide as st
    from strangetide import nlp

    sc = st.load_scenario("data/scenarios/sgn_han_b738.json")
    native = st.optimize(sc)
    res = nlp.refine(sc, native)          # ExperimentalWarning on first use
    res.outcome, res.improved, res.trajectory.fuel_used
"""

from __future__ import annotations

import math
import warnings

from . import _core
from ._core import OptimizationResult, OptimizerSettings, Problem, Scenario

__all__ = ["available", "refine", "NlpNotBuiltError", "ExperimentalWarning", "RefineOptions"]


class NlpNotBuiltError(RuntimeError):
    """This strangetide build has no NLP (see the module docstring for the flags)."""


class ExperimentalWarning(UserWarning):
    """The NLP is experimental and unsupported."""


def available() -> bool:
    """True when this build includes the experimental NLP."""
    return bool(getattr(_core, "nlp_available", False))


def _require() -> None:
    if not available():
        raise NlpNotBuiltError(
            "strangetide was built without the experimental NLP; reconfigure with "
            "-DSTRANGETIDE_EXPERIMENTAL_NLP=ON -DSTRANGETIDE_WITH_CASADI=ON -DSTRANGETIDE_BUILD_PYTHON=ON "
            "(preset windows-mingw-nlp or macos-nlp, plus STRANGETIDE_BUILD_PYTHON)"
        )


if available():
    RefineOptions = _core.NlpRefineOptions
    NlpOutcome = _core.NlpOutcome
    NlpResult = _core.NlpResult
    __all__ += ["NlpOutcome", "NlpResult"]
else:  # placeholder so the name exists; constructing it explains what is missing
    class RefineOptions:  # type: ignore[no-redef]
        def __init__(self, *args, **kwargs):
            _require()


_warned = False


def refine(
    problem: Problem | Scenario,
    native: OptimizationResult,
    settings: OptimizerSettings | None = None,
    options: "RefineOptions | None" = None,
    *,
    refine_rounds: int | None = None,
    max_wall_time: float | None = None,
    max_iter: int | None = None,
    hermite_simpson: bool | None = None,
    start_time: float | None = None,
    print_level: int | None = None,
):
    """Refine ``native`` (from :func:`strangetide.optimize`) with the NLP.

    ``problem`` is the scenario (or its problem) that ``native`` was optimized
    on; ``settings`` the optimizer settings used (default: the scenario's), from
    which the rollout settings and the cruise Mach bounds are taken. Keyword
    arguments override fields of ``options``. ``start_time`` (s along the native
    trajectory, default: its top of climb) is where the NLP takes over.

    Returns an ``NlpResult``: ``outcome`` (Verified / Unverified / Failed),
    ``trajectory`` (the NLP's if verified and better, else the native fallback),
    ``fallback``, ``improved``, objectives, solve statistics and replay errors.
    The GIL is released during the solve.
    """
    _require()
    global _warned
    if not _warned:
        warnings.warn("strangetide.nlp is experimental and unsupported", ExperimentalWarning, stacklevel=2)
        _warned = True

    if isinstance(problem, Scenario):
        prob = problem.problem
        opt = problem.optimizer if settings is None else settings
    else:
        prob = problem
        opt = OptimizerSettings() if settings is None else settings

    o = _core.NlpRefineOptions() if options is None else options
    for name, value in (
        ("refine_rounds", refine_rounds),
        ("max_wall_time", max_wall_time),
        ("max_iter", max_iter),
        ("hermite_simpson", hermite_simpson),
        ("start_time", start_time),
        ("print_level", print_level),
    ):
        if value is not None:
            setattr(o, name, value)
    if o.start_time is not None and not math.isnan(o.start_time) and o.start_time < 0:
        raise ValueError("start_time must be >= 0 s (or NaN for the native top of climb)")
    return _core._nlp_refine(prob, native, opt, o)
