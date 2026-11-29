"""Tests for dynamic route compilation, weather variation, geodesy LTP, and restart/splice."""

from __future__ import annotations

import numpy as np
import pytest

import strangetide as st


def _make_tf_plan(origin: st.LatLon, waypoints_nm: list[tuple[str, float, float]]) -> st.FlightPlan:
    ltp = st.geo.LocalTangentPlane(origin)
    plan = st.FlightPlan()
    plan.id = "dynamic-tma"
    legs: list[st.PlanLeg] = []
    for idx, (ident, east_nm, north_nm) in enumerate(waypoints_nm):
        leg = st.PlanLeg()
        leg.id = f"leg-{idx}"
        leg.type = st.LegType.IF if idx == 0 else st.LegType.TF
        leg.fix_ident = ident
        leg.fix = ltp.reverse(east_nm * st.units.nm, north_nm * st.units.nm)
        legs.append(leg)
    plan.legs = legs
    return plan


def test_dynamic_flight_plan_compile_and_simulate() -> None:
    sc = st.make_first_build_scenario(headwind_kt=20.0)
    origin = st.LatLon(10.8, 106.6)

    # Straight 35 NM approach into FAF at origin
    direct_plan = _make_tf_plan(origin, [("ENTRY", -35.0, 0.0), ("JOIN", -6.0, 0.0), ("FAF", 0.0, 0.0)])
    direct_plan.legs[-1].altitude = st.AltitudeWindow()
    direct_plan.legs[-1].altitude.lower = 3000.0 * st.units.ft
    direct_plan.legs[-1].altitude.upper = 3000.0 * st.units.ft
    direct_plan.legs[-1].altitude.datum = st.AltitudeDatum.Qnh
    direct_plan.legs[-1].altitude.tolerance = 100.0 * st.units.ft

    opts = st.CompileOptions()
    opts.design_ground_speed = 220.0 * st.units.kt
    direct_route = st.compile_plan(direct_plan, opts)
    assert direct_route.length == pytest.approx(35.0 * st.units.nm, rel=1e-3)

    # Dogleg variant (+4 NM lateral offset) should be longer and arrive later
    dogleg_plan = _make_tf_plan(
        origin,
        [("ENTRY", -35.0, 0.0), ("VEC1", -25.0, 4.0), ("VEC2", -12.0, 4.0), ("JOIN", -6.0, 0.0), ("FAF", 0.0, 0.0)],
    )
    dogleg_route = st.compile_plan(dogleg_plan, opts)
    assert dogleg_route.length > direct_route.length

    prob = sc.problem.copy()
    prob.route = direct_route
    prob.initial.position = direct_plan.legs[0].fix
    prob.initial.altitude = 9000.0 * st.units.ft
    prob.initial.altitude_datum = st.AltitudeDatum.Qnh
    prob.initial.speed = 230.0 * st.units.kt
    prob.initial.speed_basis = st.SpeedBasis.CAS
    prob.initial.heading_deg = None
    prob.initial.flap_detent = 0
    prob.initial.gear_down = False
    prob.initial.fuel = 4000.0
    prob.gate.leg_index = -1
    prob.gate.min_flap_detent = -1
    prob.gate.gear_down = False

    prof = st.ProfileParams()
    prof.descent_mode = st.DescentMode.Path
    prof.descent_cas = 230.0 * st.units.kt

    sim_st = st.SimSettings()
    sim_st.sample_interval = 2.0

    tr_direct = st.simulate(prob, prof, sim_st)
    assert tr_direct.reached_gate
    assert tr_direct.t_start == pytest.approx(0.0)

    prob_dogleg = prob.copy()
    prob_dogleg.route = dogleg_route
    tr_dogleg = st.simulate(prob_dogleg, prof, sim_st)
    assert tr_dogleg.reached_gate
    assert tr_dogleg.t_end > tr_direct.t_end


def test_compile_plan_error_handling() -> None:
    empty_plan = st.FlightPlan()
    with pytest.raises(st.StrangetideError) as exc:
        st.compile_plan(empty_plan)
    assert exc.value.diagnostics is not None
    assert exc.value.diagnostics.has_errors

    route, diags = st.compile_plan(empty_plan, raise_on_error=False)
    assert route is None
    assert diags.has_errors


def test_weather_builders_and_assignment() -> None:
    sc = st.make_first_build_scenario(headwind_kt=0.0)
    prob_head = sc.problem.copy()
    prob_tail = sc.problem.copy()

    # First-build route flies west; wind from 270 is headwind, wind from 090 is tailwind
    prob_head.weather = st.make_column_weather(from_deg=270.0, speed_low=15.0, speed_high=35.0)
    prob_tail.weather = st.make_column_weather(from_deg=90.0, speed_low=15.0, speed_high=35.0)

    sim_st = sc.optimizer.rollout.copy()
    sim_st.record_samples = False
    tr_head, tr_tail = st.simulate_many([(prob_head, sc.baseline), (prob_tail, sc.baseline)], settings=sim_st)
    assert tr_head.reached_gate and tr_tail.reached_gate
    assert tr_head.t_end > tr_tail.t_end

    # Layered weather builder
    layers = [
        st.wind_from(0.0, 270.0, 5.0),
        st.wind_from(5000.0, 270.0, 20.0),
    ]
    prob_layered = sc.problem.copy()
    prob_layered.weather = st.make_layered_weather(profile=layers)
    tr_layered = st.simulate(prob_layered, sc.baseline, sim_st)
    assert tr_layered.reached_gate


def test_geodesy_and_local_tangent_plane_batch() -> None:
    origin = st.LatLon(10.8188, 106.6519)
    ltp = st.geo.LocalTangentPlane(origin)

    east_in = np.array([-20.0, -10.0, 0.0, 5.0]) * st.units.nm
    north_in = np.array([15.0, -5.0, 0.0, 12.0]) * st.units.nm

    lats, lons = ltp.reverse_many(east_in, north_in)
    east_out, north_out = ltp.forward_many(lats, lons)

    np.testing.assert_allclose(east_out, east_in, atol=1e-4)
    np.testing.assert_allclose(north_out, north_in, atol=1e-4)

    # Check direct/inverse consistency
    d = st.geo.direct(origin, 90.0, 10.0 * st.units.nm)
    inv = st.geo.inverse(origin, d.point)
    assert inv.distance == pytest.approx(10.0 * st.units.nm, abs=1e-3)
    assert inv.azi1_deg == pytest.approx(90.0, abs=1e-4)


def test_restart_problem_and_splice_trajectory() -> None:
    sc = st.make_first_build_scenario(headwind_kt=30.0)
    sim_st = sc.optimizer.rollout.copy()
    sim_st.record_samples = True
    sim_st.sample_interval = 5.0

    full = st.simulate(sc.problem, sc.baseline, sim_st)
    assert full.reached_gate

    t_split = 0.5 * full.t_end
    restarted = st.restart_problem(sc.problem, full, t_split)
    assert restarted.initial.elapsed > 0.0
    assert restarted.initial.elapsed <= t_split

    remapped = st.remap_schedule(sc.baseline, sc.problem, restarted)
    suffix = st.simulate(restarted, remapped, sim_st)
    assert suffix.reached_gate
    assert suffix.t_start == pytest.approx(restarted.initial.elapsed)

    spliced = st.splice_trajectory(full, suffix, restarted.initial.elapsed, sc.problem.time_cost, sc.problem.soft)
    assert spliced.reached_gate
    assert spliced.t_end == pytest.approx(full.t_end, abs=2.0)
    assert spliced.fuel_used == pytest.approx(full.fuel_used, rel=5e-3)


def test_scenario_assembly_helpers() -> None:
    sc = st.make_first_build_scenario(headwind_kt=20.0)
    seqs = st.default_config_sequences(sc.problem.aircraft)
    assert len(seqs) >= 1
    assert st.auto_flap_detent(sc.problem) >= 0
    assert st.distance_to_gate(sc.problem, 0.0) > 0.0
    s = st.station_at_distance_to_gate(sc.problem, 10.0 * st.units.nm)
    assert 0.0 <= s <= sc.problem.route.length
    assert isinstance(st.request_full_cpu_performance(), bool)
