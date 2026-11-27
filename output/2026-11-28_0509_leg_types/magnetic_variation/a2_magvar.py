"""Magnetic variation: published TF/CF courses vs true geodesic courses, compared
with navaid station declinations under several policies. Also theta/rho fields."""
import collections, math, random, statistics, sys
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from load import load, inverse, wrap180, fnum, nearest_navaid

D = load()
nav = D["navaids"]
vors = [r for lst in nav.values() for r in lst if r["vor"]]
print("navaids:", sum(len(v) for v in nav.values()), "VOR flag:", len(vors),
      "VOR with decl 0:", sum(1 for r in vors if r["decl"] == 0.0),
      "non-VOR with decl != 0:", sum(1 for lst in nav.values() for r in lst if not r["vor"] and r["decl"] != 0.0))
print("field 13 values (VOR):", collections.Counter(r["f13"] for r in vors).most_common(5))
print("field 10/11 (all):", collections.Counter((r["f10"], r["f11"]) for lst in nav.values() for r in lst).most_common(8))

# Grid index of VORs for nearest lookup.
grid = collections.defaultdict(list)
for r in vors:
    grid[(int(math.floor(r["lat"])), int(math.floor(r["lon"])))].append(r)


def nearest_vor(lat, lon, max_cells=6):
    best, bd = None, 1e18
    la, lo = int(math.floor(lat)), int(math.floor(lon))
    for k in range(0, max_cells):
        for i in range(la - k, la + k + 1):
            for j in range(lo - k, lo + k + 1):
                if max(abs(i - la), abs(j - lo)) != k:
                    continue
                for r in grid.get((i, j % 360 if j >= 180 else j), []):
                    d = (r["lat"] - lat) ** 2 + ((r["lon"] - lon) * math.cos(math.radians(lat))) ** 2
                    if d < bd:
                        best, bd = r, d
        if best is not None and k >= 1:
            break
    return best


def stats(name, xs):
    if not xs:
        print(name, "no data")
        return
    a = sorted(abs(x) for x in xs)
    n = len(xs)
    print(f"{name}: n={n} mean={statistics.fmean(xs):+.3f} sd={statistics.pstdev(xs):.3f} "
          f"median|r|={a[n // 2]:.3f} p90={a[int(0.9 * n)]:.3f} p99={a[int(0.99 * n)]:.3f} "
          f"<=0.5:{sum(x <= 0.5 for x in a) / n:.1%} <=1:{sum(x <= 1 for x in a) / n:.1%} <=2:{sum(x <= 2 for x in a) / n:.1%}")


random.seed(1)
res = collections.defaultdict(list)
theta_res, rho_res = collections.defaultdict(list), collections.defaultdict(list)
dist_res = []
samples = []
airports = list(D["procs"].items())
for icao, ap in airports:
    a = ap["airport"]
    if not a:
        continue
    alat, alon = float(a[3]), float(a[4])
    av = nearest_vor(alat, alon)
    for kind, name, qual, typ, legs in ap["blocks"]:
        prev = None
        for n, p in legs:
            t = p[0]
            pos = None
            if t in ("IF", "TF", "CF", "DF", "FA", "FC", "FD", "FM", "AF", "RF", "PI", "HM", "HA", "HF"):
                la, lo = fnum(p, 2), fnum(p, 3)
                if la is not None and lo is not None and (la != 0 or lo != 0):
                    pos = (la, lo)
            # theta / rho for fix legs with a navaid
            if pos and t in ("TF", "CF", "FC", "FD", "FA", "FM", "AF", "PI", "IF") and len(p) > 7:
                navid = p[5] if t != "IF" else p[4]
                th, rh = (fnum(p, 6), fnum(p, 7)) if t != "IF" else (fnum(p, 5), fnum(p, 6))
                if navid and th is not None and rh is not None and rh > 0:
                    nv, nd = nearest_navaid(nav, navid, pos[0], pos[1])
                    if nv and nd < 200 * 1852:
                        dist, az, _ = inverse(nv["lat"], nv["lon"], pos[0], pos[1])
                        theta_res[t].append((wrap180(th - az), nv["decl"], nv["vor"]))
                        rho_res[t].append(rh - dist / 1852)
            if t in ("TF", "CF") and pos and prev and len(p) > 9:
                crs = fnum(p, 8)
                dist, az1, az2 = inverse(prev[0], prev[1], pos[0], pos[1])
                if crs and dist > 2 * 1852:
                    r = wrap180(crs - az2)
                    # policies
                    navid = p[5]
                    rec = None
                    if navid:
                        nv, nd = nearest_navaid(nav, navid, pos[0], pos[1])
                        if nv and nv["vor"] and nd < 200 * 1852:
                            rec = nv
                    nf = nearest_vor(pos[0], pos[1])
                    res["none (decl=0)"].append(r)
                    if rec:
                        res["recommended VOR"].append(r + rec["decl"])
                    if nf:
                        res["nearest VOR to fix"].append(r + nf["decl"])
                    if av:
                        res["nearest VOR to airport"].append(r + av["decl"])
                    res["recommended VOR else nearest to airport"].append(r + (rec or av or {"decl": 0})["decl"])
                    if t == "CF" and fnum(p, 9):
                        dist_res.append(fnum(p, 9) - dist / 1852)
                    if len(samples) < 12 and random.random() < 0.001:
                        samples.append((icao, name, t, p[1], crs, round(az2, 2), rec["ident"] if rec else None,
                                        rec["decl"] if rec else None, av["ident"] if av else None, av["decl"] if av else None))
            if pos:
                prev = pos
            elif t not in ("HM", "HA", "HF"):
                prev = None

print("\n== course residual (published - true course at the fix) + declination; ideal 0 (magnetic = true - east variation)")
for k, v in res.items():
    stats(k, v)
print("\n== CF field 9 minus geodesic distance from the previous fix (NM)")
stats("CF distance", dist_res)
print("\n== theta (field 6) minus true bearing navaid->fix, and + declination")
for t, v in theta_res.items():
    stats(f"{t} theta - true", [x for x, _, _ in v])
    stats(f"{t} theta - true + decl", [x + d for x, d, _ in v])
    stats(f"{t} rho - dist (NM)", rho_res[t])
print("\nsamples:")
for s in samples:
    print(s)
