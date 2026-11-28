# Published reference-point comparisons

[Numerical results](reference_checks.txt) · [Generator](build_model.py)

- Static ICAO LTO fuel flow at 7%, 30%, 85% and 100% rated thrust was 0.104, 0.312, 0.935 and 1.132 kg/s per engine. The generated table reproduces those points and is monotonic with thrust. [ICAO EEDB, row 3CM026](https://www.easa.europa.eu/en/domains/environment/icao-aircraft-engine-emissions-databank)
- The installed climb anchor is 25.05 kN per engine at FL350/M.80 ISA. The full-flap approach speed anchor is 136 kt at 66 t. These values constrain the model directly. [CFM56-5B training](https://fliphtml5.com/ognnl/ucwj/A320_%28CFM56-5A_-5B%29/) · [Airbus airport planning §3-5-0](https://aircraft.airbus.com/sites/g/files/jlcbta126/files/2024-06/AC_A320_0624.pdf)
- Airbus's 60 t in-cruise quick check gives approximate cruise-only burn rates by differencing the 1,975 and 2,025 NM rows at the same flight level. The fit uses FL310 and FL390 and assumes 55 t representative mass and Mach .76. At the held-out FL350 point it predicts 4.492 kg/NM against 4.560 kg/NM derived from Airbus, a 1.5% low result. The comparison checks the combined cruise drag and fuel model against a planning reference. [Airbus Performance Training Manual, FCOM 2 §2.05.50 quick check](https://classicjetsims.com/downloads/A318-A321_PTM.pdf)
