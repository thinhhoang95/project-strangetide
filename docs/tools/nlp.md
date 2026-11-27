# tools/nlp

Toolchain checks for the optional milestone-5 sparse-NLP backend (see [milestone5_setup.md](../milestone5_setup.md)).

- `casadi_smoke.cpp`: builds a constrained Rosenbrock problem with CasADi `Opti` and solves it with Ipopt. It is built only with `-DSTRANGETIDE_WITH_CASADI=ON`, as ctest `nlp_casadi_ipopt_smoke`.
- `smoke_ipopt.py`: a minimum-time double integrator by direct multiple shooting (free phase duration, RK4 map). It also lists the available NLP plugins.
- `requirements.txt`: pinned Python environment (casadi 3.8.2, numpy 2.5.5).
