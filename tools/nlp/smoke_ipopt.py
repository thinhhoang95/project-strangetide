"""Toolchain check for the Python side of the milestone-5 NLP work.

Solves a small direct-multiple-shooting problem (a point mass reaching a fixed
position with free final time) with CasADi Opti and Ipopt/MUMPS, the
formulation pattern planned for the phase transcription, and reports the solver
plugins available. Exit code 0 on success.
"""

import sys

import casadi as ca


def main() -> int:
    print("CasADi", ca.__version__,
          "| nlpsol:", [p for p in ("ipopt", "fatrop", "sqpmethod", "blocksqp") if ca.has_nlpsol(p)],
          "| MUMPS:", ca.has_linsol("mumps"))

    # Double integrator x'' = u, |u| <= 1, from rest at 0 to rest at 1, minimum time.
    n = 20
    opti = ca.Opti()
    X = opti.variable(2, n + 1)  # position, velocity at shooting nodes
    U = opti.variable(1, n)
    T = opti.variable()          # free phase duration, as in the normalized-tau phases
    x = ca.SX.sym("x", 2)
    u = ca.SX.sym("u")
    rhs = ca.Function("rhs", [x, u], [ca.vertcat(x[1], u)])
    dt = T / n
    for k in range(n):  # one RK4 step per interval (fixed integration map)
        xk, uk = X[:, k], U[:, k]
        k1 = rhs(xk, uk)
        k2 = rhs(xk + dt / 2 * k1, uk)
        k3 = rhs(xk + dt / 2 * k2, uk)
        k4 = rhs(xk + dt * k3, uk)
        opti.subject_to(X[:, k + 1] == xk + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    opti.subject_to(opti.bounded(-1, U, 1))
    opti.subject_to(X[:, 0] == ca.vertcat(0, 0))
    opti.subject_to(X[:, n] == ca.vertcat(1, 0))
    opti.subject_to(T >= 0.1)
    opti.minimize(T)
    opti.set_initial(T, 3.0)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "sb": "yes"})
    sol = opti.solve()
    t_opt = float(sol.value(T))
    ok = abs(t_opt - 2.0) < 1e-3  # bang-bang optimum: T = 2 sqrt(distance / u_max)
    print(f"minimum-time double integrator: T = {t_opt:.6f} (expected 2.0) {'ok' if ok else 'WRONG'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
