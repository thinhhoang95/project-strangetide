# Leg layouts and magnetic variation (AIRAC cycle 2501)

Scripts over every `proc/*.txt` (16,127 airports), `Navaids.txt` and `Airports.txt`
of the licensed cycle (not committed; `STRANGETIDE_AIRAC_DIR`). Run with
`python -I a1_counts.py` etc.; the parsed cache goes to the system temp directory.
Geodesics: Vincenty on WGS-84.

| Script | Output | Question |
|---|---|---|
| `a1_counts.py` | [a1_counts.txt](a1_counts.txt) | leg counts, field counts, previous/next leg types, first leg per block kind |
| `a2_magvar.py` | [a2_magvar.txt](a2_magvar.txt) | theta/rho fields against navaid geometry; first variation comparison |
| `a3_fields.py` | [a3_fields.txt](a3_fields.txt) | CF course vs true course on distance-consistent legs, by variation policy; FD/CD/VD, PI, CI/VI, CR/VR, VM, AF, FC, DF, CA/VA fields |
| `a5_more.py` | [a5_more.txt](a5_more.txt) | runway headings, ILS courses, hold inbound courses, the first SID leg against the runway |

## Results

- **Counts** match the task's: CF 102,858, DF 51,802, CA 38,037, HM 24,566, AF 15,863, CI 11,484, VI 9,154, VA 9,072, FD 8,502, VM 8,236, FC 4,540, FA 4,180, CD 4,078, FM 3,734, PI 2,430, VD 794, CR 706, VR 235. VVTS: CF 160, DF 76, VD 36, AF 30, CI 27, HM 22, VA 12, VI 10, CA 10, RF 9, FD 7.
- **Layouts** (see [docs/airac_format.md](../../../docs/airac_format.md)): every record of a type has the same field count; the inferred fields check out against geometry (AF theta + declination vs the true bearing of its fix: median 0.001 deg, 94.7 % within 0.5 deg; AF boundary radial vs the previous fix: median 0.011 deg; FD field 7 = field 9 in 8,502 of 8,502; PI field 8 = theta ± 45 in 2,430 of 2,430).
- **Sign:** true = magnetic + declination (east positive). Without a variation the CF residual has median 5.0 deg; with it, 0.16-0.29 deg.
- **Policy** (recommended VOR when it names one, else the VOR nearest the airport), over 38,491 distance-consistent CF legs: median |residual| 0.28 deg, 64.6 % within 0.5 deg, 79.1 % within 1 deg, 87.3 % within 2 deg, mean +0.55 deg. Recommended VOR alone (19,280 legs): median 0.16 deg, 88.7 % within 1 deg. Nearest VOR to the fix instead of the airport: no better (0.29 deg).
- **First SID leg** (CA/VA on the runway course, n = 23,187) against the runway's true bearing: median 0.39 deg, 77 % within 1 deg.
- **Tail:** p90 2.7 deg, p99 29 deg. Stale station declinations (SFO: 17 E in the file) and CF legs whose start is not on the course make it; the compiler flies a CF fix to fix when its start is within 5 deg of the course, so a stale declination does not create a spurious intercept.
