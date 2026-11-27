# geodesy

- `inverse`, `direct`: WGS-84 geodesics via GeographicLib (pimpl, not in public headers).
- `GeodesicPath`: a cached `GeodesicLine`. `position(s)`; `project(p)` gives the iterative foot point and signed cross-track, with a warm start. It also returns the foot point's azimuth on request, which saves a second position call.
- `meridian_radius`, `normal_radius`, `wrap180`, `wrap360`, `wrap_pi`.
- `LocalTangentPlane`: ENU forward/reverse for short-range geometry (fly-over construction).
