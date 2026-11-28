"""Build the B738 JSON package and report comparisons with public references."""

import copy
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator, RegularGridInterpolator
from scipy.optimize import least_squares, minimize_scalar


BATCH = Path(__file__).resolve().parent
DATA = BATCH.parents[1] / "data" / "aircraft"
FT = 0.3048
KT = 1852 / 3600
G = 9.80665
R = 287.05287
P0 = 101325
T0 = 288.15
RHO0 = P0 / R / T0
S = 124.6
RATED_KN = 116.99
CLIMB_REF_KN = 5962 * 4.4482216152605 / 1000  # MTU, installed at FL350 / M.80 ISA.

# Approximate readings from the AFM chart reproduced by Nita (DLRK 2012, p. 17).
# The first series represents the nearly coincident low-Mach curves (M.30–.60).
# Use points where the printed curves can be distinguished at the chosen CL.
POLAR_FIT = {
    .50: [(.25, .0209), (.30, .0219), (.40, .02465), (.50, .0279), (.55, .0298), (.60, .0325), (.65, .0360)],
    .78: [(.30, .02302), (.40, .02572), (.50, .02924), (.55, .03178), (.60, .03513), (.65, .03893)],
    .80: [(.30, .02352), (.40, .02630), (.50, .03035), (.55, .03307), (.60, .03789), (.65, .04543)],
    .82: [(.25, .02387), (.35, .02615), (.45, .03033), (.50, .03357), (.55, .0388)],
}
POLAR_CHECK = [(.30, .02326), (.40, .02598), (.50, .02976), (.55, .03224), (.60, .03602), (.65, .04004)]

# Boeing D6-27370-800-ARO, PI.21.2 and PI.21.9. LRC and clean holding,
# respectively. Fields: pressure altitude (ft), mass (t), Mach, kg/h/engine.
CRUISE_FIT = [
    (25000, 50, .595, 944), (25000, 65, .645, 1155), (25000, 75, .692, 1348),
    (29000, 60, .676, 1082), (29000, 70, .730, 1275), (29000, 80, .765, 1446),
    (33000, 60, .739, 1096), (33000, 70, .774, 1259), (33000, 75, .784, 1338),
    (39000, 55, .765, 928), (39000, 65, .790, 1085), (39000, 70, .791, 1179),
]
CRUISE_CHECK = [
    (35000, 50, .710, 914), (35000, 60, .763, 1088), (35000, 65, .777, 1166),
    (35000, 70, .787, 1244), (35000, 75, .792, 1321),
]
HOLD_FIT = [(5000, 50, 191, 920), (10000, 60, 211, 1060), (20000, 70, 231, 1180)]

# Boeing D6-27370-7Q8-SHA, PI-QRH.70.6. Fields: mass (t) and VREF (kt).
VREF_FIT = {"15": [(50, 136), (60, 149), (65, 156)],
            "30": [(50, 129), (60, 142), (65, 148)],
            "40": [(50, 122), (60, 135), (65, 141)]}
VREF_CHECK = {"15": 143, "30": 136, "40": 128}  # At 55 t.


def isa(feet):
    height = feet * FT
    lapse = 0.0065
    temperature = T0 - lapse * min(height, 11000)
    pressure = P0 * (temperature / T0) ** (G / (R * lapse))
    pressure *= math.exp(-G * max(0, height - 11000) / (R * temperature))
    return pressure, temperature


def mach_from_cas(feet, knots):
    impact = P0 * ((1 + 0.2 * (knots * KT)**2 / (1.4 * R * T0))**3.5 - 1)
    return math.sqrt(5 * ((1 + impact / isa(feet)[0])**(2 / 7) - 1))


def q_area(feet, mach):
    return 0.7 * isa(feet)[0] * mach**2 * S


def drag_coefficient(mach, cl, polar):
    cd_min, k, cl_at_min, critical_mach, slope, factor = polar
    return cd_min + k * (cl - cl_at_min)**2 + factor * np.maximum(0, mach - critical_mach + slope * cl)**4


def drag(feet, mach, tonnes, polar):
    qs = q_area(feet, mach)
    cl = tonnes * 1000 * G / qs
    return qs * drag_coefficient(mach, cl, polar)


def smoothstep(value):
    x = min(1, max(0, value))
    return x * x * (3 - 2 * x)


# Adapt the Battel and Young thrust lapse shapes as implemented in OpenAP.
# Blend the regimes and use the MTU installed maximum-climb reference directly.
def climb_kn(feet, mach):
    delta = isa(feet)[0] / P0
    bypass = 5.1
    gas_generator = 0.0606 * bypass + 0.6337
    a = -0.4327 * delta**2 + 1.3855 * delta + 0.0472
    z = 0.9106 * delta**3 - 1.7736 * delta**2 + 1.8697 * delta
    x = 0.1377 * delta**3 - 0.4374 * delta**2 + 1.3003 * delta
    ram_drag = 0.377 * (1 + bypass) / math.sqrt((1 + 0.82 * bypass) * gas_generator)
    low = 0.90 * RATED_KN * (a - ram_drag * z * mach + (0.23 + .19 * math.sqrt(bypass)) * x * mach**2)

    pressure_ratio = isa(feet)[0] / isa(35000)[0]
    ref_thrust = CLIMB_REF_KN
    speed_ratio = max(0.35, mach / mach_from_cas(feet, 262))
    exponent = 0.8633 + 2.667e-5 * 2500 - 0.355 * speed_ratio
    middle = ref_thrust * speed_ratio**(-0.1) * pressure_ratio**exponent
    mach_ratio = max(0.45, mach / .80)
    high = ref_thrust * (mach_ratio**(-0.11) + (1.0824 - 0.4204 * mach_ratio) * math.log(pressure_ratio))
    low_weight = 1 - smoothstep((feet - 5000) / 11000)
    high_weight = smoothstep((feet - 26000) / 7000)
    return (1 - high_weight) * (low_weight * low + (1 - low_weight) * middle) + high_weight * high


def idle_kn(feet, mach, speed_coeff):
    return RATED_KN * (isa(feet)[0] / P0) * (0.07 + speed_coeff * mach)


# Subtract cumulative straight-in distances from PI.21.8 to isolate the clean
# descent between the stated levels, using the 60 t column and M.78/280 KCAS.
DESCENT_FIT = [(15000, 25000, 31), (25000, 35000, 30)]
DESCENT_CHECK = [(19000, 29000, 31), (31000, 39000, 22)]


def descent_distance(bottom, top, idle, polar):
    heights = np.linspace(bottom, top, 201)
    machs = np.array([min(.78, mach_from_cas(h, 280)) for h in heights])
    tas = np.array([m * math.sqrt(1.4 * R * isa(h)[1]) for h, m in zip(heights, machs)])
    energy = 60000 * (G * heights * FT + .5 * tas**2)
    force = np.array([drag(h, m, 60, polar) - 2 * idle(h, m) for h, m in zip(heights, machs)])
    return np.sum(np.diff(energy) / (0.5 * (force[:-1] + force[1:]))) / 1852


# ICAO EEDB 8CM051 sea-level static LTO points. Add an assumed zero-net-thrust
# point for interpolation and extend beyond the measured maximum at end slope.
LTO_THRUST = np.array([0, .07, .30, .85, 1]) * RATED_KN
LTO_FLOW = [0.065, 0.113, 0.338, 0.999, 1.221]
LTO = PchipInterpolator(LTO_THRUST, LTO_FLOW, extrapolate=False)


def unadjusted_flow(feet, mach, thrust_kn):
    pressure, temperature = isa(feet)
    ram_ratio = 1 + .2 * mach**2
    delta = pressure / P0 * ram_ratio**3.5
    theta = temperature / T0 * ram_ratio
    corrected = thrust_kn / delta
    flow = LTO(min(RATED_KN, corrected)) + LTO.derivative()(RATED_KN) * max(0, corrected - RATED_KN)
    return delta * math.sqrt(theta) * flow


def fuel_features(feet, mach, thrust_kn):
    ram_pressure_ratio = isa(feet)[0] / P0 * (1 + .2 * mach**2)**3.5
    corrected = min(RATED_KN, max(12, thrust_kn / ram_pressure_ratio))
    return np.array([mach, mach**2, mach * (mach - .7)**2, mach * math.log(corrected / 60)])


def clean_polar(model):
    aero = model["aerodynamics"]
    clean = aero["flaps"][0]
    wave = aero["wave_drag"]
    return (clean["cd_min"], clean["k_induced"], clean["cl_at_cd_min"],
            wave["mcrit_0"], wave["mcrit_cl_slope"], wave["factor"])


def interp_table(model, name):
    table = model["engines"][name]
    axes = [np.array(axis["values"]) for axis in table["axes"]]
    if table["axes"][0]["unit"] == "m":
        axes[0] /= FT
    if len(axes) == 3 and table["axes"][2]["unit"] == "N":
        axes[2] /= 1000
    values = np.array(table["values"]).reshape(tuple(len(axis) for axis in axes))
    return RegularGridInterpolator(axes, values)


def simulate_reference_checks(prior, model, idle_coeff, mach_coeff):
    checks = [
        f"Flight idle Mach coefficient: {idle_coeff:.5f}",
        "Fuel-flow coefficients: " + ", ".join(f"{value:.5f}" for value in mach_coeff),
        "\nHoldout cruise (kg/h/engine):\nFL, mass (t), Mach, Boeing, prior, fidelity",
    ]
    errors = [[], []]
    for h, t, m, expected in CRUISE_CHECK:
        values = []
        for candidate, error in zip((prior, model), errors):
            thrust = drag(h, m, t, clean_polar(candidate)) / 2000
            value = interp_table(candidate, "fuel_flow")([[h, m, thrust]])[0] * 3600
            error.append(abs(value / expected - 1))
            values.append(value)
        checks.append(f"{h/100:g}, {t}, {m}, {expected}, {values[0]:.1f}, {values[1]:.1f}")
    checks.append("Mean absolute percentage error: " + ", ".join(f"{np.mean(e):.2%}" for e in errors))

    checks.append("\nHoldout AFM drag polar at M.79:\nCL, chart CD, prior, fidelity")
    errors = [[], []]
    for cl, expected in POLAR_CHECK:
        values = [drag_coefficient(.79, cl, clean_polar(ac)) for ac in (prior, model)]
        checks.append(f"{cl:.2f}, {expected:.5f}, {values[0]:.5f}, {values[1]:.5f}")
        for error, value in zip(errors, values):
            error.append(value - expected)
    checks.append("RMS coefficient error: " + ", ".join(f"{np.sqrt(np.mean(np.square(e))):.5f}" for e in errors))

    checks.append("\nHoldout VREF at 55 t (kt):\nFlap, Boeing, prior, fidelity")
    for flap, expected in VREF_CHECK.items():
        speeds = []
        for candidate in (prior, model):
            d = next(d for d in candidate["aerodynamics"]["flaps"] if d["name"] == flap)
            speeds.append(d["min_speed_ratio"] * math.sqrt(2 * 55000 * G / (RHO0 * S * d["cl_max"])) / KT)
        checks.append(f"{flap}, {expected}, {speeds[0]:.1f}, {speeds[1]:.1f}")

    checks.append("\nClean descent (NM):\nAltitude interval (ft), Boeing, prior, fidelity")
    for lo, hi, expected in DESCENT_FIT + DESCENT_CHECK:
        values = []
        for candidate in (prior, model):
            idle_table = interp_table(candidate, "idle_thrust")
            values.append(descent_distance(lo, hi, lambda h, m: idle_table([[h, m]])[0], clean_polar(candidate)))
        checks.append(f"{lo}–{hi}, {expected}, {values[0]:.1f}, {values[1]:.1f}")

    checks.append("\nBoeing 65 t buffet check at 37,800 ft and M.79 (g):\nBoeing, prior, fidelity")
    reserves = []
    for candidate in (prior, model):
        buffet = candidate["aerodynamics"]["buffet_onset_cl"]
        cl = np.interp(.79, buffet["axes"][0]["values"], buffet["values"])
        reserves.append(q_area(37800, .79) * cl / (65000 * G))
    checks.append(f"1.40, {reserves[0]:.2f}, {reserves[1]:.2f}")

    checks.append("\nICAO static LTO fuel flow (kg/s/engine):\nThrust fraction, ICAO, prior, fidelity")
    for thrust, expected in zip(LTO_THRUST[1:], LTO_FLOW[1:]):
        values = [interp_table(ac, "fuel_flow")([[0, 0, thrust]])[0] for ac in (prior, model)]
        checks.append(f"{thrust / RATED_KN:.2f}, {expected:.3f}, {values[0]:.3f}, {values[1]:.3f}")

    checks.append("\nMax climb thrust (kN/engine):\nFL, Mach, prior, fidelity")
    for h, m in [(0, 0), (5000, .38), (15000, .54), (25000, .66), (35000, .80), (41000, .78)]:
        values = [interp_table(ac, "max_climb_thrust")([[h, m]])[0] / 1000 for ac in (prior, model)]
        checks.append(f"{h/100:g}, {m}, {values[0]:.1f}, {values[1]:.1f}")
    (BATCH / "reference_checks.txt").write_text("\n".join(checks) + "\n", encoding="utf-8")


def quantity(value, unit):
    return {"value": value, "unit": unit}


def axis(name, unit, values):
    return {"name": name, "unit": unit, "values": values}


def compact_json(data):
    contents = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
    for table in data["engines"].values():
        if not isinstance(table, dict) or "axes" not in table:
            continue
        flat = table["values"]
        width = len(table["axes"][-1]["values"])
        normal = json.dumps(flat, indent=2).replace("\n", "\n      ")
        rows = [", ".join(json.dumps(v) for v in flat[i:i + width]) for i in range(0, len(flat), width)]
        contents = contents.replace(normal, "[\n        " + ",\n        ".join(rows) + "\n      ]")
    return contents + "\n"


def main():
    prior = json.loads((DATA / "b737_800_prior.json").read_text(encoding="utf-8"))
    model = copy.deepcopy(prior)
    model.update(
        id="B738-FIDEL", version="1.0.0", name="Boeing 737-800W high-gross-weight performance model",
        airframe="737-800 passenger, blended winglets, 174200 lb MTOW",
        engine_variant="2x CFM56-7B26 (116.99 kN static takeoff each)",
        provenance=("Boeing D6-58325-7 Rev C and EASA IM.A.120 for span, masses and ceiling; "
                    "wing area corroborated by Boeing AMM 06-10-00 and NASA/TM-20250008763; "
                    "clean and wave drag fitted to a Boeing AFM chart reproduced by Nita (2012); "
                    "ICAO EEDB 8CM051 static fuel flow corrected against Boeing FCOM PI.21.2/9; "
                    "flight idle constrained by FCOM PI.21.8 descent distances; "
                    "buffet near M0.79 anchored to PI.21.1 and landing speeds to PI-QRH.70.6. "
                    "MTU installed climb datum at FL350/M0.80 anchors an estimated thrust surface. "
                    "OpenAP contributes the estimated gear increment and thrust lapse shapes. "
                    "Flap drag, speedbrakes and response dynamics use engineering estimates. "
                    "Reference-point checked for simulation. See docs/src/b737_800_fidel.md."),
    )
    model["geometry"]["wing_span"] = quantity(35.79, "m")
    model["mass"] = {k: quantity(v, "kg") for k, v in
                     dict(oew=41412, mzfw=62731, mlw=66360, mtow=79015, max_fuel=20897).items()}
    model["limits"]["vmo"]["basis"] = "CAS"

    aero = model["aerodynamics"]
    polar_points = [(m, cl, cd) for m, points in POLAR_FIT.items() for cl, cd in points]
    mach, cl, cd = np.array(polar_points).T

    def polar_residual(params):
        return drag_coefficient(mach, cl, (*params[:2], 0, *params[2:])) - cd

    fit = least_squares(polar_residual, [.020, .045, .80, .13, 25],
                        bounds=([.010, .010, .68, .03, 2], [.030, .10, .91, .32, 200]), ftol=1e-10)
    cd_min, k, mcrit_0, mcrit_slope, factor = np.round(fit.x, 6).tolist()
    aero["wave_drag"] = {"mcrit_0": mcrit_0, "mcrit_cl_slope": mcrit_slope, "factor": factor}
    aero["flaps"][0].update(cd_min=cd_min, k_induced=k, cl_at_cd_min=0)
    aero["flaps"][0]["min_speed_ratio"] = 1.36
    aero["flaps"][1]["min_speed_ratio"] = 1.35
    for d, cl in zip(aero["flaps"], [1.30, 1.60, 1.70, 1.81, 1.89, 1.97, 2.07, 2.16, 2.40]):
        d["cl_max"] = cl
        if d["name"] in VREF_FIT:
            d["min_speed_ratio"] = 1.23
            # Least-squares fit of VREF as a function of sqrt(mass).
            masses, speeds = np.array(VREF_FIT[d["name"]]).T
            scale = np.sqrt(masses) @ speeds / masses.sum()
            d["cl_max"] = round(2 * 1000 * G * (1.23 / (KT * scale))**2 / (RHO0 * S), 4)

    # Use uncapped, buffet-limited 1.30 g points from FCOM PI.21.1. The
    # long-range schedule near these heights is approximately M.79.
    buffet_cl = np.median([1.3 * t * 1000 * G / q_area(h, .79)
                           for t, h in [(65, 39400), (70, 37900), (75, 36400)]])
    aero["buffet_onset_cl"] = {
        "axes": [axis("mach", "1", [0, .3, .45, .6, .7, .75, .78, .79, .80, .82, .85, .90])],
        "unit": "1", "values": [1.30, 1.30, 1.18, 1.01, .90, .84, .81, round(buffet_cl, 3), .74, .62, .45, .30],
    }
    model["approach_sequences"] += [["1", "5", "GEAR", "15", "30"], ["1", "5", "GEAR", "15", "40"]]

    polar = clean_polar(model)
    def idle_error(coeff):
        return sum((descent_distance(lo, hi, lambda h, m: 1000 * idle_kn(h, m, coeff), polar) - target)**2
                   for lo, hi, target in DESCENT_FIT)

    idle_coeff = minimize_scalar(idle_error, bounds=(-.065, .025), method="bounded").x
    fuel_points = CRUISE_FIT + [(h, t, mach_from_cas(h, v), flow / 1.05) for h, t, v, flow in HOLD_FIT]
    flow_features = []
    log_corrections = []
    for h, t, m, flow in fuel_points:
        t_kn = drag(h, m, t, polar) / 2000
        flow_features.append(fuel_features(h, m, t_kn))
        log_corrections.append(math.log(flow / (unadjusted_flow(h, m, t_kn) * 3600)))
    mach_coeff = np.linalg.lstsq(flow_features, log_corrections, rcond=None)[0]
    heights = [-2000, 0, 1500, 3000, *range(5000, 43001, 2000)]
    machs = [0, .05, .10, .15, .20, .25, .30, .35, .40, .45, .50, .55, .60,
             .64, .68, .72, .74, .76, .78, .79, .80, .82, .85, .90]
    thrusts = [0, 2, 4, 6, 8.1893, 10, 12, 15, 18, 20, 22, 24, 26, 28, 30,
               35.097, 40, 45, 50, 55, 60, 70, 80, 90, 99.4415, 110, 116.99, 125, 140]
    axes = [axis("pressure_altitude", "ft", heights), axis("mach", "1", machs)]
    grid = [(h, m) for h in heights for m in machs]
    engines = model["engines"]
    engines["flat_rating_isa_dev"] = quantity(10, "K")
    engines["thrust_lapse_per_K"] = .008
    engines["max_climb_thrust"] = {"axes": axes, "unit": "N", "values": [round(1000 * climb_kn(h, m), 1) for h, m in grid]}
    engines["idle_thrust"] = {"axes": axes, "unit": "N",
                             "values": [round(1000 * idle_kn(h, m, idle_coeff), 1) for h, m in grid]}
    engines["fuel_flow"] = {
        "axes": axes + [axis("thrust_per_engine", "N", [t * 1000 for t in thrusts])], "unit": "kg/s",
        "values": [round(unadjusted_flow(h, m, t) * math.exp(fuel_features(h, m, t) @ mach_coeff), 6)
                   for h, m in grid for t in thrusts],
    }
    (DATA / "b737_800_cfm56_7b26.json").write_text(compact_json(model), encoding="utf-8")
    simulate_reference_checks(prior, model, idle_coeff, mach_coeff)


if __name__ == "__main__":
    main()
