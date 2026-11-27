import collections, sys, time
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from load import load

t0 = time.time()
D = load()
print("loaded", round(time.time() - t0, 1), "s;", len(D["procs"]), "airports")
cnt = collections.Counter()
nf = collections.defaultdict(collections.Counter)
prev_t = collections.defaultdict(collections.Counter)
next_t = collections.defaultdict(collections.Counter)
first_in_kind = collections.defaultdict(collections.Counter)
kinds = collections.Counter()
sid_types = collections.Counter()
for icao, ap in D["procs"].items():
    for kind, name, qual, typ, legs in ap["blocks"]:
        kinds[kind] += 1
        if kind == "SID":
            sid_types[typ] += 1
        for i, (n, p) in enumerate(legs):
            t = p[0]
            cnt[t] += 1
            nf[t][len(p)] += 1
            prev_t[t][legs[i - 1][1][0] if i else "START"] += 1
            next_t[t][legs[i + 1][1][0] if i + 1 < len(legs) else "END"] += 1
            if i == 0:
                first_in_kind[kind][t] += 1
print("blocks", dict(kinds))
print("SID route types", dict(sid_types))
for t, c in cnt.most_common():
    print(f"{t:3s} {c:7d} fields={dict(nf[t].most_common(4))}")
    print("     prev:", dict(prev_t[t].most_common(8)))
    print("     next:", dict(next_t[t].most_common(8)))
for k, c in first_in_kind.items():
    print("first leg of", k, dict(c.most_common(10)))
