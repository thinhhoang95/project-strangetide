# Public reference comparison

The generated engine table reproduces the four ICAO `3IA008` static fuel-flow points. The CONF FULL speed proxy reproduces the Airbus 140 kt reference for 75.5 t. These are calibration anchors. [ICAO EEDB](https://www.easa.europa.eu/en/domains/environment/icao-aircraft-engine-emissions-databank) · [Airbus airport planning, §3-5-0](https://aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-02/Airbus-techdata-AC_A321_0322%20%282%29.pdf?pubDate=20250731)

At FL350, three held-out combinations from 62 to 77 t and Mach .70 to .76 averaged 0.71% absolute difference from the published A321 cruise regression. That measures agreement with the regression used to tune the fuel surface. The climb thrust value printed in the output is an extrapolated estimate. [Turgut et al. (2014), Table 2](https://doi.org/10.1016/j.ast.2014.04.012) · [Numeric output](reference_checks.txt) · [Generator](build_model.py)
