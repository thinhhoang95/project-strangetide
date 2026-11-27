In commercial avionics (governed by ARINC 424), each of the following three constraints has four formal inequality descriptors and specific mathematical details for a CasADi + IPOPT formulation.

### A. Required Time of Arrival (RTA)

* **FMS Descriptors:**
* **AT:** Arrive at waypoint $i$ at $t_i = t_{\text{RTA}}$ (within an operational tolerance $\epsilon_t$, typically $\pm 6\text{ s}$ to $\pm 30\text{ s}$ depending on airspace PBN requirements).
* **AT OR AFTER (Not Before):** $t_i \ge t_{\min}$
* **AT OR BEFORE (Not After):** $t_i \le t_{\max}$
* **WINDOW (Between):** $t_{\min} \le t_i \le t_{\max}$


* **CasADi / IPOPT Formulation:** Place each constrained waypoint at a phase boundary $k$ with free phase durations $\Delta T_j \gt 0$. Cumulative arrival time $t_k = \sum_{j=1}^{k} \Delta T_j$ becomes a direct algebraic expression constrained as $t_{\min} \le t_k \le t_{\max}$.

### B. Altitude Constraints

* **FMS Descriptors:** At waypoint $i$, encode as a single unified box constraint $h_{\min,i} \le h(t_i) \le h_{\max,i}$:
* **AT ($h^*$):** $h_{\min,i} = h_{\max,i} = h^*$
* **AT OR ABOVE (Floor):** $h_{\min,i} = h_{\text{floor}}$, $h_{\max,i} = +\infty$
* **AT OR BELOW (Ceiling):** $h_{\min,i} = -\infty$, $h_{\max,i} = h_{\text{ceil}}$
* **BETWEEN (Window):** $h_{\min,i} \lt h_{\max,i}$


* **Barometric vs. Geometric Nuance:** Below the **Transition Altitude** (e.g., 18,000 ft in North America; airport-specific in Europe and Asia), constraints are referenced to local QNH. Above the **Transition Level**, constraints are **Flight Levels** (pressure altitude referenced to $1013.25\text{ hPa}$). In non-ISA weather ($\Delta T_{\text{ISA}} \neq 0$), a Flight Level’s geometric altitude shifts relative to its pressure altitude—keep your atmospheric model consistent when evaluating both wind grids and ATC altitude gates.

### C. Speed Constraints

* **FMS Descriptors:** Same four forms (**AT**, **AT OR ABOVE**, **AT OR BELOW**, **BETWEEN**), expressed as **CAS** below the crossover altitude (typically FL260–FL310) and **Mach** above it.
* **Two Operational Rules Often Missed:**
1. **Global Regulatory Speed Limit:** Most airspaces enforce $V_{\text{CAS}} \le 250\text{ kt}$ below $10{,}000\text{ ft}$—*unless* the aircraft’s minimum clean speed exceeds $250\text{ kt}$ (common on heavy widebodies like a loaded 747/777), in which case the legal floor overrides to $\max(250\text{ kt},\; V_{\min,\text{clean}})$.
2. **Cumulative Speed Persistence:** On a STAR/arrival, an "AT OR BELOW 220 kt" constraint at waypoint $i$ typically remains active for all subsequent waypoints until cleared—the aircraft does not slow to 220 kt for the fix and then accelerate back to 250 kt immediately afterward.


* **CasADi Formulation:** Since your 4-DOF state integrates $V_{\text{TAS}}$, constrain the smooth compressible output $V_{\text{CAS}}(V_{\text{TAS}}, h)$ or $M = V_{\text{TAS}} / a(h)$ directly at the node and across subsequent phases if persistent.

---

## 2. Crucial CasADi + IPOPT Tip: Hard vs. Soft Constraints

Real FMSs distinguish between **unbreakable physics/safety limits** and **ATC requests that can become unachievable** (triggering cockpit scratchpad alerts like `UNABLE RTA`, `UNABLE NEXT ALT`, or `DRAG REQUIRED`). Mirror that exact design in IPOPT:

* **Keep Strictly Hard:** 4-DOF ODE dynamics, structural weight limits (`MTOW`, `MLW`, `MZFW`), placard speeds ($V_{MO}/M_{MO}, V_{FE}, V_{LO}$), 1.3g buffet boundary, reserve fuel floor, and terrain clearance.
* **Make Optionally Soft (via Slack Variables):** Waypoint RTA, tight altitude windows, and speed gates. Introduce non-negative slack variables $s_t, s_h, s_v \ge 0$:

$$t_{\min} - s_{t,\text{low}} \le t_k \le t_{\max} + s_{t,\text{high}}$$



and add a heavy penalty $W_s (s^2 + \alpha s)$ to your objective $J$. If the flight plan is feasible, IPOPT drives $s = 0$ exactly. If the plan is physically impossible (e.g., an impossible RTA or a deceleration trap with too little track distance), **IPOPT still converges cleanly** and reports the exact shortfall (e.g., *"38 seconds late"* or *"420 ft high at WPT2"*), instead of crashing with an opaque infeasibility error.