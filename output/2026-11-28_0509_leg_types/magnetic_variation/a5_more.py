"""Runway headings, hold inbound courses, CA/VA vs runway heading: magnetic or true."""
import sys, collections
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from load import load, inverse, wrap180, fnum, nearest_navaid
from helpers import nearest_vor, stats
D = load(); nav = D["navaids"]
rwy, rwy_ils, hold, hold_nav, ca_rwy = [], [], [], [], []
air_var = {}
for icao, ap in D["procs"].items():
    a = ap["airport"]
    if not a: continue
    apos = (float(a[3]), float(a[4]))
    av = nearest_vor(*apos)
    dec = av["decl"] if av else 0.0
    rws = ap["runways"]
    true_brg = {}
    for ident, r in rws.items():
        try:
            hdg, length, lat, lon = float(r[2]), float(r[3]), float(r[8]), float(r[9])
        except (ValueError, IndexError):
            continue
        # opposite end: number +/- 18, swap L/R
        num = int(ident[:2]); suf = ident[2:]
        opp = "%02d" % ((num + 18 - 1) % 36 + 1) + {"L": "R", "R": "L"}.get(suf, suf)
        if opp in rws:
            o = rws[opp]
            d, az1, _ = inverse(lat, lon, float(o[8]), float(o[9]))
            if d > 500:
                true_brg[ident] = az1
                rwy.append(wrap180(hdg - az1) + dec)
                if r[5] == "1" and fnum(r, 7):
                    rwy_ils.append(wrap180(fnum(r, 7) - az1) + dec)
    for kind, name, qual, typ, legs in ap["blocks"]:
        prev = None
        for i, (n, p) in enumerate(legs):
            t = p[0]
            if t in ("HM", "HA", "HF") and prev is not None and prev[0] in ("CF",):
                # hold inbound course aligned with the inbound CF course (published, both magnetic)
                c_in = fnum(prev, 8); c_h = fnum(p, 8)
                if c_in is not None and c_h is not None and abs(wrap180(c_in - c_h)) < 3 and fnum(prev, 9) and fnum(prev, 9) > 3:
                    pass
            if t in ("HM", "HA", "HF") and prev is not None and prev[0] in ("TF", "CF") and len(prev) > 3:
                # compare hold inbound course + decl with the true course of the arriving leg when nearly aligned
                pp = None
                for j in range(i - 2, -1, -1):
                    q = legs[j][1]
                    if q[0] in ("IF", "TF", "CF", "DF") and fnum(q, 2):
                        pp = (fnum(q, 2), fnum(q, 3)); break
                if pp:
                    d, _, az2 = inverse(pp[0], pp[1], fnum(prev, 2), fnum(prev, 3))
                    r = wrap180(fnum(p, 8) - az2)
                    if d > 3 * 1852 and abs(r + dec) < 10:
                        hold.append(r + dec)
            if kind == "SID" and i == 0 and t in ("CA", "VA") and qual[-3:].lstrip("RW") in true_brg:
                ca_rwy.append(wrap180(fnum(p, 2) - true_brg[qual[-3:].lstrip("RW")]) + dec)
            prev = p
stats("runway heading (f2) - true bearing + decl(nearest VOR to airport)", rwy)
stats("ILS course (f7) - true bearing + decl", rwy_ils)
stats("hold inbound course - arriving true course + decl (aligned holds, |r|<10)", hold)
stats("first SID CA/VA course - runway true bearing + decl", ca_rwy)
