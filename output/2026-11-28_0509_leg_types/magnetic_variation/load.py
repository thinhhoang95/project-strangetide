"""Shared loader for the AIRAC layout analysis (run with python -I)."""
import math, os, glob, pickle, tempfile

# The licensed cycle (STRANGETIDE_AIRAC_DIR); the parsed cache stays outside the repository.
AIRAC = os.environ.get("STRANGETIDE_AIRAC_DIR", r"D:\project-strangetide\airac\airac")
CACHE = os.path.join(tempfile.gettempdir(), "strangetide_airac_layout_cache.pkl")

A = 6378137.0
F = 1 / 298.257223563
B = A * (1 - F)


def inverse(lat1, lon1, lat2, lon2):
    """Vincenty inverse: (distance m, azi1 deg, azi2 deg)."""
    if abs(lat1 - lat2) < 1e-12 and abs(lon1 - lon2) < 1e-12:
        return 0.0, 0.0, 0.0
    L = math.radians(lon2 - lon1)
    U1 = math.atan((1 - F) * math.tan(math.radians(lat1)))
    U2 = math.atan((1 - F) * math.tan(math.radians(lat2)))
    sU1, cU1, sU2, cU2 = math.sin(U1), math.cos(U1), math.sin(U2), math.cos(U2)
    lam = L
    for _ in range(200):
        sl, cl = math.sin(lam), math.cos(lam)
        ss = math.hypot(cU2 * sl, cU1 * sU2 - sU1 * cU2 * cl)
        if ss == 0:
            return 0.0, 0.0, 0.0
        cs = sU1 * sU2 + cU1 * cU2 * cl
        sig = math.atan2(ss, cs)
        sa = cU1 * cU2 * sl / ss
        c2a = 1 - sa * sa
        c2sm = cs - 2 * sU1 * sU2 / c2a if c2a != 0 else 0.0
        C = F / 16 * c2a * (4 + F * (4 - 3 * c2a))
        lp = lam
        lam = L + (1 - C) * F * sa * (sig + C * ss * (c2sm + C * cs * (-1 + 2 * c2sm * c2sm)))
        if abs(lam - lp) < 1e-12:
            break
    u2 = c2a * (A * A - B * B) / (B * B)
    AA = 1 + u2 / 16384 * (4096 + u2 * (-768 + u2 * (320 - 175 * u2)))
    BB = u2 / 1024 * (256 + u2 * (-128 + u2 * (74 - 47 * u2)))
    ds = BB * ss * (c2sm + BB / 4 * (cs * (-1 + 2 * c2sm * c2sm) - BB / 6 * c2sm * (-3 + 4 * ss * ss) * (-3 + 4 * c2sm * c2sm)))
    s = B * AA * (sig - ds)
    a1 = math.degrees(math.atan2(cU2 * sl, cU1 * sU2 - sU1 * cU2 * cl))
    a2 = math.degrees(math.atan2(cU1 * sl, -sU1 * cU2 + cU1 * sU2 * cl))
    return s, a1 % 360, a2 % 360


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def load():
    if os.path.exists(CACHE):
        with open(CACHE, "rb") as f:
            return pickle.load(f)
    navaids = {}
    with open(os.path.join(AIRAC, "Navaids.txt"), encoding="latin-1") as f:
        for line in f:
            p = [x.strip() for x in line.rstrip("\r\n").split(",")]
            if len(p) < 13 or not p[0]:
                continue
            try:
                rec = dict(ident=p[0], name=p[1], freq=float(p[2]), vor=p[3] == "1", dme=p[4] == "1",
                           lat=float(p[6]), lon=float(p[7]), region=p[9], f10=p[10], f11=p[11],
                           decl=float(p[12]), f13=p[13] if len(p) > 13 else "")
            except ValueError:
                continue
            navaids.setdefault(p[0], []).append(rec)
    waypoints = {}
    with open(os.path.join(AIRAC, "Waypoints.txt"), encoding="latin-1") as f:
        for line in f:
            p = [x.strip() for x in line.rstrip("\r\n").split(",")]
            if len(p) < 3:
                continue
            try:
                waypoints.setdefault(p[0], []).append((float(p[1]), float(p[2])))
            except ValueError:
                pass
    procs = {}  # icao -> dict(airport, runways, terminal, blocks=[(kind,name,qual,type,[fields...])])
    for path in glob.glob(os.path.join(AIRAC, "proc", "*.txt")):
        icao = os.path.splitext(os.path.basename(path))[0]
        if icao.startswith("._"):
            continue
        ap = dict(airport=None, runways={}, terminal={}, blocks=[])
        cur = None
        with open(path, encoding="latin-1") as f:
            for n, line in enumerate(f, 1):
                line = line.rstrip("\r\n")
                if not line.strip():
                    cur = None
                    continue
                p = [x.strip() for x in line.split(",")]
                k = p[0]
                if k == "A":
                    ap["airport"] = p
                elif k == "R":
                    ap["runways"][p[1]] = p
                elif k == "P":
                    try:
                        ap["terminal"][p[1]] = (float(p[2]), float(p[3]))
                    except (ValueError, IndexError):
                        pass
                elif k in ("SID", "STAR", "APPTR", "FINAL"):
                    cur = [k, p[1] if len(p) > 1 else "", p[2] if len(p) > 2 else "", p[3] if len(p) > 3 else "", []]
                    ap["blocks"].append(cur)
                elif cur is not None:
                    cur[4].append((n, p))
        procs[icao] = ap
    data = dict(navaids=navaids, waypoints=waypoints, procs=procs)
    with open(CACHE, "wb") as f:
        pickle.dump(data, f)
    return data


def fnum(p, i, default=None):
    try:
        return float(p[i])
    except (ValueError, IndexError):
        return default


def nearest_navaid(navaids, ident, lat, lon, vor_only=False):
    best, bd = None, 1e18
    for r in navaids.get(ident, []):
        if vor_only and not r["vor"]:
            continue
        d = inverse(lat, lon, r["lat"], r["lon"])[0]
        if d < bd:
            best, bd = r, d
    return best, bd
