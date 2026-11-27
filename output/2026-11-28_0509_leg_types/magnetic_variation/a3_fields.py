"""Field semantics checks for the path terminators that are not fix-to-fix."""
import collections, math, statistics, sys
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from load import load, inverse, wrap180, fnum, nearest_navaid
from helpers import nearest_vor, stats

D = load()
nav = D["navaids"]


def navaid(ident, near):
    if not ident:
        return None
    r, d = nearest_navaid(nav, ident, near[0], near[1])
    return r if r and d < 250 * 1852 else None


def pos_of(p):
    la, lo = fnum(p, 2), fnum(p, 3)
    if la is None or lo is None or (la == 0 and lo == 0):
        return None
    return (la, lo)


course_pol = collections.defaultdict(list)
fd = collections.Counter()
fd_eq = collections.Counter()
fd_dme_vs_start = []
pi = collections.defaultdict(list)
pi_f9 = collections.Counter()
pi_rho = collections.Counter()
ci_f3 = collections.Counter()
ci_nav = collections.Counter()
cr_check = []
vm_check = []
vm_latlon_zero = collections.Counter()
af_boundary = []
af_turn_check = collections.Counter()
fc_start = collections.Counter()
fc_dist = []
df_f = collections.Counter()
ca_alt = collections.Counter()
fa_f = collections.Counter()
for icao, ap in D["procs"].items():
    a = ap["airport"]
    if not a:
        continue
    apos = (float(a[3]), float(a[4]))
    av = nearest_vor(*apos)
    for kind, name, qual, typ, legs in ap["blocks"]:
        prevpos = None
        for i, (n, p) in enumerate(legs):
            t = p[0]
            nxt = legs[i + 1][1] if i + 1 < len(legs) else None
            pos = pos_of(p) if t in ("IF", "TF", "CF", "DF", "FA", "FC", "FD", "FM", "AF", "RF", "PI", "HM", "HA", "HF") else None
            if t == "CF" and pos and prevpos:
                dist, a1, a2 = inverse(prevpos[0], prevpos[1], pos[0], pos[1])
                crs, dpub = fnum(p, 8), fnum(p, 9)
                if dist > 3 * 1852 and dpub and abs(dpub - dist / 1852) < 0.15:
                    r = wrap180(crs - a2)
                    rec = navaid(p[5], pos)
                    nf = nearest_vor(*pos)
                    course_pol["none"].append(r)
                    if rec and rec["vor"]:
                        course_pol["recommended VOR (when a VOR)"].append(r + rec["decl"])
                    if rec and not rec["vor"]:
                        course_pol["recommended non-VOR navaid -> nearest VOR to airport"].append(r + (av["decl"] if av else 0))
                    if nf:
                        course_pol["nearest VOR to the fix"].append(r + nf["decl"])
                    if av:
                        course_pol["nearest VOR to the airport"].append(r + av["decl"])
                    rr = rec if rec and rec["vor"] else av
                    course_pol["POLICY: recommended VOR, else nearest VOR to airport"].append(r + (rr["decl"] if rr else 0))
            if t in ("FD", "CD", "VD"):
                f7, f9 = fnum(p, 7), fnum(p, 9)
                fd[(t, "f6=0" if fnum(p, 6) == 0 else "f6!=0", "f7==f9" if f7 == f9 else ("f7=0" if f7 == 0 else "f7!=f9"))] += 1
                start = pos if t == "FD" else prevpos
                nv = navaid(p[5], start or apos)
                if t == "FD" and pos and nv:
                    d0 = inverse(nv["lat"], nv["lon"], pos[0], pos[1])[0] / 1852
                    fd_dme_vs_start.append((f9 or 0) - d0)
            if t == "PI":
                th, rho, c8, f9 = fnum(p, 6), fnum(p, 7), fnum(p, 8), fnum(p, 9)
                pi_f9[f9] += 1
                pi_rho[rho] += 1
                turn = p[4]
                sigma = 1 if turn == "2" else -1 if turn == "1" else 0
                pi["course8 - (theta + sigma*45)"].append(wrap180(c8 - (th + sigma * 45)))
                if nxt and nxt[0] == "CF":
                    pi["theta - (next CF course + 180)"].append(wrap180(th - (fnum(nxt, 8) + 180)))
                    pi["PI fix == next CF fix"].append(0 if nxt[1] == p[1] else 1)
            if t in ("CI", "VI"):
                ci_f3[(t, p[3])] += 1
                ci_nav[(t, bool(p[2]))] += 1
            if t in ("CR", "VR") and nxt is not None:
                nv = navaid(p[2], prevpos or apos)
                npos = pos_of(nxt)
                if nv and npos and nxt[0] in ("CF", "TF", "DF", "FD", "FC", "FA"):
                    # does the next fix lie on the radial (true = radial + decl)?
                    _, az, _ = inverse(nv["lat"], nv["lon"], npos[0], npos[1])
                    cr_check.append(wrap180(fnum(p, 3) + nv["decl"] - az))
            if t == "VM":
                la, lo = fnum(p, 1), fnum(p, 2)
                vm_latlon_zero[la == 0 and lo == 0] += 1
                if prevpos and la is not None and (la or lo):
                    vm_check.append(inverse(prevpos[0], prevpos[1], la, lo)[0] / 1852)
            if t == "AF" and prevpos:
                nv = navaid(p[5], pos)
                if nv:
                    _, az, _ = inverse(nv["lat"], nv["lon"], prevpos[0], prevpos[1])
                    af_boundary.append(wrap180(fnum(p, 8) + nv["decl"] - az))
                    # turn direction vs sweep sign from boundary to theta
                    sw = wrap180(fnum(p, 6) - fnum(p, 8))
                    af_turn_check[(p[4], "cw" if sw > 0 else "ccw")] += 1
            if t == "FC":
                fc_start["fix == previous fix" if prevpos and pos and inverse(*prevpos, *pos)[0] < 50 else "other"] += 1
            if t == "DF":
                df_f[(p[6], p[7], p[13] if len(p) > 13 else "", p[14] if len(p) > 14 else "")] += 1
            if t in ("CA", "VA"):
                ca_alt[(t, p[3])] += 1
            if t in ("FA", "FM"):
                fa_f[(t, p[9], p[12] if len(p) > 12 else "")] += 1
            if pos:
                prevpos = pos
            elif t in ("CA", "VA", "CI", "VI", "VM", "FM", "CD", "VD", "CR", "VR"):
                prevpos = None

print("== CF course (field 8) vs true course from the previous fix, distance-consistent legs only (|f9 - dist| < 0.15 NM, > 3 NM)")
for k, v in course_pol.items():
    stats(k, v)
print("\n== FD/CD/VD field patterns (theta f6, rho f7, distance f9):")
for k, c in fd.most_common(12):
    print("  ", k, c)
stats("FD: field 9 minus the start fix's distance from the navaid (NM)", fd_dme_vs_start)
print("\n== PI")
for k, v in pi.items():
    stats(k, v)
print("  field 9 values:", pi_f9.most_common(6))
print("  rho values:", pi_rho.most_common(6))
print("\n== CI/VI field 3:", ci_f3.most_common(8), "navaid present:", dict(ci_nav))
print("\n== CR/VR: next fix bearing vs radial + decl")
stats("radial + decl - bearing(navaid->next fix)", cr_check)
print("\n== VM lat/lon all-zero:", dict(vm_latlon_zero))
stats("VM lat/lon distance from the previous fix (NM)", vm_check)
print("\n== AF boundary radial (f8) + decl - bearing(navaid->previous fix)")
stats("AF boundary", af_boundary)
print("  AF turn vs boundary->theta sense:", dict(af_turn_check))
print("\n== FC start:", dict(fc_start))
print("== DF fields 6,7,13,14:", df_f.most_common(6))
print("== CA/VA altitude code:", ca_alt.most_common(8))
print("== FA/FM f9 (alt code), f12:", fa_f.most_common(10))
