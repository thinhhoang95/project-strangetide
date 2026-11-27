"""VOR grid and stats helpers."""
import collections, math, statistics
from load import load
nav = load()["navaids"]
vors = [r for lst in nav.values() for r in lst if r["vor"]]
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


