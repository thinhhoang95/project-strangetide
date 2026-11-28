"""Strangetide Python bindings (nanobind).

Wraps the C++20 4D airliner trajectory prediction and fixed-route optimization
library with NumPy array accessors and GIL-free native batch threading.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

import os as _os
import sys as _sys

if _sys.platform == "win32":
    # Builds with the experimental NLP import libcasadi: register the DLL
    # directories the build recorded, plus any in STRANGETIDE_DLL_DIRS.
    try:
        from ._runtime_dirs import DLL_DIRS as _dll_dirs
    except ImportError:
        _dll_dirs = []
    for _d in [*_dll_dirs, *filter(None, _os.environ.get("STRANGETIDE_DLL_DIRS", "").split(_os.pathsep))]:
        if _os.path.isdir(_d):
            _os.add_dll_directory(_d)

from . import _core
from ._core import (
    K_INF,
    AircraftModel,
    AltitudeDatum,
    AltitudeWindow,
    CandidateSummary,
    CompiledRoute,
    ConfigStep,
    ConfigStepKind,
    ConstraintForm,
    CrossingKind,
    CrossingRecord,
    DecisionBounds,
    Diagnostic,
    Diagnostics,
    EventRecord,
    FlapDetent,
    FlightPlan,
    GateSpec,
    GuidanceGains,
    HoldExit,
    HoldSpec,
    InitialState,
    IntegratorKind,
    LatLon,
    LegType,
    MarginRecord,
    ModelOptions,
    OptimizationOutcome,
    OptimizationResult,
    OptimizationSummary,
    OptimizerSettings,
    PathPoint,
    PathProjection,
    PlanLeg,
    Problem,
    ProfileParams,
    ReplayReport,
    ReplayTolerances,
    ReserveSpec,
    RolloutCacheStats,
    RouteCrossing,
    RouteSegment,
    RunStatus,
    Scenario,
    SegmentKind,
    Severity,
    SimSettings,
    SoftConstraintPolicy,
    SpeedBasis,
    SpeedBound,
    SpeedPlacard,
    SpeedWindow,
    TimeWindow,
    Trajectory,
    TrajectorySummary,
    TurnDirection,
    VerticalMode,
    DescentMode,
    VerticalPlan,
    baro_altitude,
    cas_from_mach,
    crossing_report,
    describe_profile,
    estimate_tod_station,
    format_utc,
    isa_pressure,
    make_first_build_scenario,
    margin_report,
    optimization_report,
    parse_utc,
    plan_vertical_profile,
    pressure_altitude_of,
    pressure_at_baro_altitude,
    trajectory_json,
    trajectory_summary,
    units,
)


class StrangetideError(RuntimeError):
    """Base error raised by strangetide Python wrappers."""

    def __init__(self, message: str, diagnostics: Diagnostics | None = None) -> None:
        super().__init__(message)
        self.diagnostics = diagnostics


class ScenarioError(StrangetideError):
    """Raised when loading or parsing a scenario fails with error diagnostics."""


def _format_diag_error(context: str, diags: Diagnostics) -> str:
    text = diags.to_string().strip()
    if text:
        return f"{context}:\n{text}"
    return f"{context}: failed with no diagnostic details"


def load_scenario_file(
    path: str | Path,
    *,
    raise_on_error: bool = True,
) -> Scenario | tuple[Scenario | None, Diagnostics]:
    """Load a scenario from a JSON file path.

    When ``raise_on_error`` is True (default), returns ``Scenario`` or raises
    ``ScenarioError`` carrying ``.diagnostics``. When False, returns
    ``(scenario_or_None, diagnostics)``.
    """
    p = str(Path(path))
    sc, diags = _core._load_scenario_file(p)
    if raise_on_error:
        if sc is None or diags.has_errors:
            raise ScenarioError(_format_diag_error(f"Failed to load scenario '{p}'", diags), diags)
        return sc
    return sc, diags


def parse_scenario_json(
    text: str,
    *,
    base_dir: str | Path = ".",
    raise_on_error: bool = True,
) -> Scenario | tuple[Scenario | None, Diagnostics]:
    """Parse a scenario from a JSON string.

    ``base_dir`` is used to resolve relative aircraft package or AIRAC paths.
    """
    sc, diags = _core._parse_scenario_json(text, str(base_dir))
    if raise_on_error:
        if sc is None or diags.has_errors:
            raise ScenarioError(_format_diag_error("Failed to parse scenario JSON", diags), diags)
        return sc
    return sc, diags


def load_scenario(
    source: str | Path | Mapping[str, Any],
    *,
    base_dir: str | Path = ".",
    raise_on_error: bool = True,
) -> Scenario | tuple[Scenario | None, Diagnostics]:
    """Load a scenario from a file path, JSON string, or Python dict."""
    if isinstance(source, Mapping):
        text = json.dumps(source)
        return parse_scenario_json(text, base_dir=base_dir, raise_on_error=raise_on_error)
    if isinstance(source, Path):
        return load_scenario_file(source, raise_on_error=raise_on_error)
    if isinstance(source, str):
        stripped = source.lstrip()
        if stripped.startswith("{") or stripped.startswith("["):
            return parse_scenario_json(source, base_dir=base_dir, raise_on_error=raise_on_error)
        return load_scenario_file(source, raise_on_error=raise_on_error)
    raise TypeError(f"Unsupported scenario source type: {type(source).__name__}")


def simulate(
    problem: Problem | Scenario,
    profile: ProfileParams | None = None,
    settings: SimSettings | None = None,
) -> Trajectory:
    """Run a forward 4D trajectory rollout.

    Accepts either a ``Problem`` (defaulting ``profile`` to ``ProfileParams()``
    and ``settings`` to ``SimSettings()``) or a ``Scenario`` (defaulting
    ``profile`` to ``scenario.baseline`` and ``settings`` to
    ``scenario.optimizer.rollout`` with ``record_samples=True``).
    """
    if isinstance(problem, Scenario):
        sc = problem
        prob = sc.problem
        prof = sc.baseline if profile is None else profile
        if settings is None:
            st = sc.optimizer.rollout.copy()
            st.record_samples = True
        else:
            st = settings
        return _core._simulate(prob, prof, st)
    prof = ProfileParams() if profile is None else profile
    st = SimSettings() if settings is None else settings
    return _core._simulate(problem, prof, st)


def replay(
    problem: Problem | Scenario,
    profile: ProfileParams | None,
    candidate: Trajectory,
    tolerances: ReplayTolerances | None = None,
    rollout: SimSettings | None = None,
) -> ReplayReport:
    """Independently replay a candidate trajectory with Dormand-Prince 5(4) + extremum search."""
    if isinstance(problem, Scenario):
        sc = problem
        prob = sc.problem
        prof = sc.baseline if profile is None else profile
        ro = sc.optimizer.rollout if rollout is None else rollout
    else:
        prob = problem
        prof = ProfileParams() if profile is None else profile
        ro = rollout
    tol = ReplayTolerances() if tolerances is None else tolerances
    return _core._replay(prob, prof, candidate, tol, ro)


def optimize(
    problem: Problem | Scenario,
    baseline: ProfileParams | OptimizerSettings | None = None,
    settings: OptimizerSettings | None = None,
) -> OptimizationResult:
    """Run the fixed-route schedule optimizer with independent replay acceptance.

    Supports:
      - ``optimize(scenario)`` / ``optimize(scenario, settings=...)``
      - ``optimize(problem, baseline, settings)``
      - ``optimize(problem, settings)`` (2-argument shorthand when passing ``OptimizerSettings``)
    """
    if isinstance(baseline, OptimizerSettings) and settings is None:
        settings = baseline
        baseline = None

    if isinstance(problem, Scenario):
        sc = problem
        prob = sc.problem
        base = sc.baseline if baseline is None else baseline
        os_ = sc.optimizer if settings is None else settings
        return _core._optimize(prob, base, os_)

    base = ProfileParams() if baseline is None else baseline
    os_ = OptimizerSettings() if settings is None else settings
    return _core._optimize(problem, base, os_)


def _normalize_sim_jobs(
    jobs: Iterable[Any],
    default_settings: SimSettings | None,
) -> list[tuple[Problem, ProfileParams, SimSettings]]:
    base_settings = SimSettings() if default_settings is None else default_settings
    normalized: list[tuple[Problem, ProfileParams, SimSettings]] = []
    for job in jobs:
        if isinstance(job, Scenario):
            st = default_settings if default_settings is not None else job.optimizer.rollout.copy()
            if default_settings is None:
                st.record_samples = True
            normalized.append((job.problem, job.baseline, st))
        elif isinstance(job, Problem):
            normalized.append((job, ProfileParams(), base_settings))
        elif isinstance(job, Sequence) and len(job) == 2:
            prob, prof = job
            if isinstance(prob, Scenario):
                prob = prob.problem
            prof = ProfileParams() if prof is None else prof
            normalized.append((prob, prof, base_settings))
        elif isinstance(job, Sequence) and len(job) == 3:
            prob, prof, st = job
            if isinstance(prob, Scenario):
                prob = prob.problem
            prof = ProfileParams() if prof is None else prof
            st = base_settings if st is None else st
            normalized.append((prob, prof, st))
        else:
            raise TypeError(
                "Each simulate_many job must be (problem, profile), "
                "(problem, profile, settings), a Scenario, or a Problem"
            )
    return normalized


def _normalize_opt_jobs(
    jobs: Iterable[Any],
    default_settings: OptimizerSettings | None,
) -> list[tuple[Problem, ProfileParams, OptimizerSettings]]:
    base_settings = OptimizerSettings() if default_settings is None else default_settings
    normalized: list[tuple[Problem, ProfileParams, OptimizerSettings]] = []
    for job in jobs:
        if isinstance(job, Scenario):
            os_ = default_settings if default_settings is not None else job.optimizer
            normalized.append((job.problem, job.baseline, os_))
        elif isinstance(job, Problem):
            normalized.append((job, ProfileParams(), base_settings))
        elif isinstance(job, Sequence) and len(job) == 2:
            prob, base = job
            if isinstance(prob, Scenario):
                os_ = default_settings if default_settings is not None else prob.optimizer
                prob = prob.problem
            else:
                os_ = base_settings
            base = ProfileParams() if base is None else base
            normalized.append((prob, base, os_))
        elif isinstance(job, Sequence) and len(job) == 3:
            prob, base, os_ = job
            if isinstance(prob, Scenario):
                prob = prob.problem
            base = ProfileParams() if base is None else base
            os_ = base_settings if os_ is None else os_
            normalized.append((prob, base, os_))
        else:
            raise TypeError(
                "Each optimize_many job must be (problem, baseline), "
                "(problem, baseline, settings), a Scenario, or a Problem"
            )
    return normalized


def simulate_many(
    jobs: Iterable[Any],
    *,
    settings: SimSettings | None = None,
    threads: int = 0,
    summary_only: bool = False,
) -> list[Trajectory] | list[TrajectorySummary]:
    """Run a batch of forward rollouts on a native C++ thread pool (GIL released).

    Each job may be ``(problem, profile)``, ``(problem, profile, settings)``,
    a ``Scenario``, or a ``Problem``. Results are deterministic and preserve
    input order. Pass ``summary_only=True`` to skip recording/copying samples.
    """
    norm = _normalize_sim_jobs(jobs, settings)
    return _core._simulate_many(norm, int(threads), bool(summary_only))


def optimize_many(
    jobs: Iterable[Any],
    *,
    settings: OptimizerSettings | None = None,
    threads: int = 0,
    summary_only: bool = False,
) -> list[OptimizationResult] | list[OptimizationSummary]:
    """Run a batch of schedule optimizations on a native C++ thread pool (GIL released).

    Each job may be ``(problem, baseline)``, ``(problem, baseline, settings)``,
    a ``Scenario``, or a ``Problem``. Results are deterministic and preserve
    input order. Pass ``summary_only=True`` to return lightweight summaries.
    """
    norm = _normalize_opt_jobs(jobs, settings)
    return _core._optimize_many(norm, int(threads), bool(summary_only))


__all__ = [
    "K_INF",
    "AircraftModel",
    "AltitudeDatum",
    "AltitudeWindow",
    "CandidateSummary",
    "CompiledRoute",
    "ConfigStep",
    "ConfigStepKind",
    "ConstraintForm",
    "CrossingKind",
    "CrossingRecord",
    "DecisionBounds",
    "Diagnostic",
    "Diagnostics",
    "EventRecord",
    "FlapDetent",
    "FlightPlan",
    "GateSpec",
    "GuidanceGains",
    "HoldExit",
    "HoldSpec",
    "InitialState",
    "IntegratorKind",
    "LatLon",
    "LegType",
    "MarginRecord",
    "ModelOptions",
    "OptimizationOutcome",
    "OptimizationResult",
    "OptimizationSummary",
    "OptimizerSettings",
    "PathPoint",
    "PathProjection",
    "PlanLeg",
    "Problem",
    "ProfileParams",
    "ReplayReport",
    "ReplayTolerances",
    "ReserveSpec",
    "RolloutCacheStats",
    "RouteCrossing",
    "RouteSegment",
    "RunStatus",
    "Scenario",
    "ScenarioError",
    "SegmentKind",
    "Severity",
    "SimSettings",
    "SoftConstraintPolicy",
    "SpeedBasis",
    "SpeedBound",
    "SpeedPlacard",
    "SpeedWindow",
    "StrangetideError",
    "TimeWindow",
    "Trajectory",
    "TrajectorySummary",
    "TurnDirection",
    "VerticalMode",
    "DescentMode",
    "VerticalPlan",
    "baro_altitude",
    "cas_from_mach",
    "crossing_report",
    "describe_profile",
    "estimate_tod_station",
    "format_utc",
    "isa_pressure",
    "load_scenario",
    "load_scenario_file",
    "make_first_build_scenario",
    "margin_report",
    "optimization_report",
    "optimize",
    "optimize_many",
    "parse_scenario_json",
    "parse_utc",
    "plan_vertical_profile",
    "pressure_altitude_of",
    "pressure_at_baro_altitude",
    "replay",
    "simulate",
    "simulate_many",
    "trajectory_json",
    "trajectory_summary",
    "units",
]

# EXPERIMENTAL sparse NLP: strangetide.nlp (raises NlpNotBuiltError in builds without it).
from . import nlp  # noqa: E402
