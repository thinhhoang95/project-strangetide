# nlp/smooth_table

C2 surrogates of gridded data for the NLP (plan §3, "Smooth functions"). CasADi-free.

- `SmoothTable::fit(name, grid, values, outputs, pad, max_degree)` (and the per-axis `max_degrees` overload): tensor-product cubic B-spline interpolation (not-a-knot), 1–4 axes, multi-output; `max_degree` 1 gives the piecewise-linear interpolant (the path curvature table) and per-axis degrees allow lower degree along a coarse axis (e.g., quadratic time on 3D weather).
  - Coefficients use the layout of `casadi::Function::bspline`: first axis fastest, outputs interleaved fastest. The native evaluator and the CasADi function therefore evaluate the same spline.
  - Padding: `pad` (2) extra knots per side, valued by the unpadded spline's own end polynomials. Inside the data domain the result equals the unpadded fit; beyond it, it continues smoothly. Trial iterates near an edge get finite, differentiable values; CasADi's B-spline returns 0 outside its knots.
  - Padded evaluation outside the declared domain sets `out_of_domain`.
  - `eval` clamps every coordinate to the padded knot range; the CasADi stage clamps its inputs the same way, so both evaluate the same value everywhere.
- `from_table(table, pad, subdivisions)`: from a multilinear `Table`. With `subdivisions > 1` it interpolates the multilinear interpolant sampled that many times per cell (default 8 in `SurrogateOptions`). The spline then tracks what the native model evaluates between nodes.
  - With 1 subdivision, max-climb thrust differed by 0.2 % between 1000 m nodes, and the open-loop replay drifted 17 s by the gate. With 4 the gate disagreement was 0.84 s; with 8 it is 0.22 s.
- The fit solves the collocation system along each axis with a pivoted LU: rows are swapped whole, so every interchange is applied before substitution. An interleaved solve was wrong on grids that pivot, and broke the SGN-HAN weather near its gate. `tests/test_nlp_support.cpp` covers such a grid.
- `eval`, `eval_extrapolated`, `derivative(dim)` (the exact derivative B-spline, one degree lower), `select_outputs`.
- `check_surrogate(spline, source, monotone_axis, positive)`: interpolation error at the nodes, deviation from the multilinear source, overshoot against cell corners, positivity, monotonicity along an axis. It reports errors and warnings as diagnostics. `build_surrogates` samples it between the dense nodes of a subdivided table (a subdivision count coprime with the table's).
