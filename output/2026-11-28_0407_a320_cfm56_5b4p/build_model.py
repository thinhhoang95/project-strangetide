"""Build the A320-214 package and check its public-reference anchors."""

import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator, RegularGridInterpolator


BATCH = Path(__file__).resolve().parent
DATA = BATCH.parents[1] / "data" / "aircraft"
G, R, P0, T0 = 9.80665, 287.05287, 101325, 288.15
KT = 1852 / 3600
AREA = 122.4
CD0, K = .018, .039
WAVE = (.809, .134, 20)
RATED = 120110
CLIMB_REF = 2554 * G
LTO_THRUST = RATED * np.array([0, .07, .30, .85, 1])
LTO_FLOW = [.060, .104, .312, .935, 1.132]
LTO = PchipInterpolator(LTO_THRUST, LTO_FLOW, extrapolate=False)

# Airbus PTM FCOM 2 extract, §2.05.50, reference initial mass 60 t.
# Difference between 1975 and 2025 NM rows removes the common descent allowance.
# Use 55 t as representative cruise mass for the differenced segments.
CRUISE_RATE = {31000: (10083 - 9842) / 50, 35000: (9518 - 9290) / 50,
               39000: (9141 - 8925) / 50}


def isa(feet):
    height = feet * .3048
    lapse = .0065
    temperature = T0 - lapse * min(height, 11000)
    pressure = P0 * (temperature / T0)**(G / (R * lapse))
    pressure *= math.exp(-G * max(0, height - 11000) / (R * temperature))
    return pressure, temperature


def thrust_lapse(mach):
    return 1 - .47 * mach + .14 * mach**2


# Installed FL350/M.80 training-data anchor and a static engineering boundary
# equal to the EASA maximum-continuous rating. Intervening lapse is estimated.
SEA_LEVEL_CLIMB = 108400
PRESSURE_EXPONENT = math.log(CLIMB_REF / (SEA_LEVEL_CLIMB * thrust_lapse(.8))) / math.log(isa(35000)[0] / P0)


def climb_thrust(feet, mach):
    return SEA_LEVEL_CLIMB * (isa(feet)[0] / P0)**PRESSURE_EXPONENT * thrust_lapse(mach)


def idle_thrust(feet, mach):
    return RATED * (isa(feet)[0] / P0) * (.07 - .05 * mach)


def static_corrected_flow(feet, mach, thrust):
    pressure, temperature = isa(feet)
    ram = 1 + .2 * mach**2
    pressure_ratio = pressure / P0 * ram**3.5
    temperature_ratio = temperature / T0 * ram
    corrected = thrust / pressure_ratio
    reference = LTO(min(RATED, corrected)) + LTO.derivative()(RATED) * max(0, corrected - RATED)
    return pressure_ratio * math.sqrt(temperature_ratio) * reference


def cruise_condition(feet, mass=55000, mach=.76):
    pressure, temperature = isa(feet)
    q_area = .7 * pressure * mach**2 * AREA
    cl = mass * G / q_area
    critical_mach, slope, factor = WAVE
    cd = CD0 + K * cl**2 + factor * max(0, mach - critical_mach + slope * cl)**4
    tas = mach * math.sqrt(1.4 * R * temperature)
    return q_area * cd / 2, tas


def correction_at(feet):
    altitude = min(39000, max(31000, feet))
    scale = []
    for level in (31000, 39000):
        thrust, tas = cruise_condition(level)
        scale.append(math.log(CRUISE_RATE[level] * tas / (2 * 1852 * static_corrected_flow(level, .76, thrust))))
    return np.interp(altitude, (31000, 39000), scale)


def flight_fuel_flow(feet, mach, thrust):
    return static_corrected_flow(feet, mach, thrust) * math.exp(correction_at(feet) * mach / .76)


def quantity(value, unit):
    return {"value": value, "unit": unit}


def axis(name, unit, values):
    return {"name": name, "unit": unit, "values": values}


def compact_json(model):
    content = json.dumps(model, indent=2, allow_nan=False)
    for key in ("max_climb_thrust", "idle_thrust", "fuel_flow"):
        table = model["engines"][key]
        flat = table["values"]
        width = len(table["axes"][-1]["values"])
        normal = json.dumps(flat, indent=2).replace("\n", "\n      ")
        rows = [", ".join(json.dumps(value) for value in flat[i:i + width]) for i in range(0, len(flat), width)]
        content = content.replace(normal, "[\n        " + ",\n        ".join(rows) + "\n      ]")
    return content + "\n"


def main():
    model = json.loads((DATA / "synthetic_twinjet.json").read_text(encoding="utf-8"))
    model.update(id="A320-214-CFM56-5B4P", name="Airbus A320-214 CFM56-5B4/P", version="1.0.0",
                 airframe="A320-214 ceo, wingtip fences, WV017, 39800 ft option",
                 engine_variant="2x CFM56-5B4/P (120.11 kN static takeoff each)", synthetic=False,
                 provenance="Airbus airport planning, EASA A.064 and E.003, and Airbus AFM for geometry, weights "
                            "and placards. ICAO 3CM026 for static fuel flow, adjusted using Airbus PTM quick-check "
                            "cruise increments. Installed FL350/M0.80 climb-thrust training datum. OpenAP supplies "
                            "initial clean and gear drag estimates. Flap limits and FULL approach speed use Airbus "
                            "references. The remaining envelope and transient model uses engineering estimates. "
                            "See docs/src/a320_cfm56_5b4p.md.")
    model["geometry"] = {"wing_area": quantity(AREA, "m2"), "wing_span": quantity(34.10, "m")}
    model["mass"] = {key: quantity(value, "kg") for key, value in
                     dict(oew=42600, mzfw=62500, mlw=66000, mtow=78000, max_fuel=19004).items()}
    aero = model["aerodynamics"]
    aero["cd_gear"] = .017
    aero["speedbrake_max_flap_detent"] = "2"
    aero["wave_drag"] = dict(zip(("mcrit_0", "mcrit_cl_slope", "factor"), WAVE))
    aero["buffet_onset_cl"] = {"axes": [axis("mach", "1", [0, .3, .45, .6, .7, .75, .78, .80, .82, .85, .90])],
                              "unit": "1", "values": [1.40, 1.40, 1.26, 1.06, .94, .85, .80, .73, .63, .48, .30]}
    aero["maneuver_reserve_g"] = 1.3
    full_clmax = 2 * 66000 * G / ((P0 / (R * T0)) * AREA * (136 * KT / 1.23)**2)
    # Detent drag and timing are effective engineering estimates. CONF 1 and 1+F
    # are separate aerodynamic states even though they share a cockpit lever position.
    rows = [
        ("0", CD0, 0, K, 1.40, 1.35, 0, 0),
        ("1", .023, .10, .041, 1.77, 1.28, 230, 7),
        ("1+F", .030, .22, .043, 1.96, 1.25, 215, 5),
        ("2", .042, .36, .045, 2.18, 1.23, 200, 6),
        ("3", .054, .49, .047, 2.35, 1.23, 185, 5),
        ("FULL", .077, .65, .050, round(full_clmax, 4), 1.23, 177, 8),
    ]
    aero["flaps"] = []
    for name, cd, cl_min, k, cl_max, ratio, limit, seconds in rows:
        detent = dict(name=name, cd_min=cd, cl_at_cd_min=cl_min, k_induced=k, cl_max=cl_max,
                      min_speed_ratio=ratio, n_struct_max=2.0 if limit else 2.5)
        if limit:
            detent.update(vfe={**quantity(limit, "kt"), "basis": "IAS"},
                          extend_time=quantity(seconds, "s"), retract_time=quantity(seconds, "s"))
        aero["flaps"].append(detent)
    model["approach_sequences"] = [["1", "2", "GEAR", "3", "FULL"], ["1", "2", "GEAR", "3"],
                                   ["1", "GEAR", "2", "3", "FULL"]]

    heights = [-2000, 0, 1500, 3000, *range(5000, 43001, 2000)]
    machs = [0, .05, .10, .15, .20, .25, .30, .35, .40, .45, .50, .55, .60,
             .64, .68, .72, .74, .76, .78, .80, .82, .85, .90]
    thrusts = sorted([0, 2000, 4000, 6000, 10000, 12000, 15000, 18000, 20000, 22000, 24000, 26000,
                      28000, 32000, 40000, 50000, 60000, 70000, 80000, 90000, 110000, 130000, 140000,
                      *[round(t, 4) for t in LTO_THRUST[1:]]])
    axes = [axis("pressure_altitude", "ft", heights), axis("mach", "1", machs)]
    grid = [(h, m) for h in heights for m in machs]
    model["engines"] = {
        "count": 2, "flat_rating_isa_dev": quantity(10, "K"), "thrust_lapse_per_K": .008,
        "spool_tau_up": quantity(3.5, "s"), "spool_tau_down": quantity(2.5, "s"),
        "max_climb_thrust": {"axes": axes, "unit": "N", "values": [round(climb_thrust(h, m), 1) for h, m in grid]},
        "idle_thrust": {"axes": axes, "unit": "N", "values": [round(idle_thrust(h, m), 1) for h, m in grid]},
        "fuel_flow": {"axes": axes + [axis("thrust_per_engine", "N", thrusts)], "unit": "kg/s",
                      "values": [round(flight_fuel_flow(h, m, t), 6) for h, m in grid for t in thrusts]},
    }
    (DATA / "a320_cfm56_5b4p.json").write_text(compact_json(model), encoding="utf-8")

    flow = np.array(model["engines"]["fuel_flow"]["values"]).reshape(len(heights), len(machs), len(thrusts))
    assert np.all(np.diff(flow, axis=2) > 0)
    lookup = RegularGridInterpolator((heights, machs, thrusts), flow)
    print(f"FULL reference speed at 66 t: {1.23 * math.sqrt(2 * 66000 * G / (P0 / (R * T0) * AREA * full_clmax)) / KT:.2f} kt")
    print(f"Max climb at FL350/M.80: {climb_thrust(35000, .80) / 1000:.3f} kN per engine")
    print("Static ICAO checks (kg/s per engine):", lookup([(0, 0, t) for t in LTO_THRUST[1:]]))
    print("Cruise (FL, Airbus kg/NM, model kg/NM, total kg/h):")
    for altitude, benchmark in CRUISE_RATE.items():
        thrust, tas = cruise_condition(altitude)
        ff = 2 * lookup([[altitude, .76, thrust]])[0]
        print(f"  {altitude / 100:.0f}  {benchmark:.3f}  {1852 * ff / tas:.3f}  {3600 * ff:.0f}")


if __name__ == "__main__":
    main()
