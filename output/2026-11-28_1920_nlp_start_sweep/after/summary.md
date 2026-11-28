# NLP Start-Point Sweep

| Scenario | Start kind | t0 s | Start state | Outcome | It | Wall s | Improved / FB | Crossing err s | Fuel err kg | Reason |
|---|---|---:|---|---|---:|---:|---|---:|---:|---|
| app_vvts_d07l_arc | t0 | 0.0 | 3114 ft, 210 kt, F0.0/G0.0 (CRUISE) | verified | 78 | 21.5 | improved | 0.038 | 0.038 | replay accepted |
| app_vvts_d07l_arc | default | 0.0 | 3114 ft, 210 kt, F0.0/G0.0 (CRUISE) | verified | 78 | 22.6 | improved | 0.038 | 0.038 | replay accepted |
| app_vvts_d07l_arc | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| app_vvts_d07l_arc | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| app_vvts_d07l_arc | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| app_vvts_d07l_arc | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| app_vvts_d07l_arc | mid_cruise | 174.4 | 3114 ft, 245 kt, F0.0/G0.0 (CRUISE) | verified | 69 | 14.3 | improved | 0.060 | 0.007 | replay accepted |
| app_vvts_d07l_arc | at_tod | 351.3 | 3114 ft, 245 kt, F0.0/G0.0 (PATH) | verified | 30 | 6.0 | fallback | 0.026 | 0.003 | replay accepted, but the replayed objective 247.239 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| app_vvts_d07l_arc | mid_descent | 423.9 | 2431 ft, 222 kt, F0.0/G0.0 (PATH) | verified | 10 | 2.0 | fallback | 0.000 | 0.000 | replay accepted, but the replayed objective 248.003 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| app_vvts_d07l_arc | at_restricted_fix | 420.5 | 2455 ft, 224 kt, F0.0/G0.0 (PATH) | verified | 9 | 2.0 | fallback | 0.001 | 0.001 | replay accepted, but the replayed objective 247.961 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| app_vvts_d07l_arc | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| app_vvts_d07l_arc | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| app_vvts_d07l_arc | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| app_vvts_d07l_arc | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| app_vvts_d07l_arc | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| app_vvts_d07l_arc | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| app_vvts_d07l_arc | before_gate_60s | 435.7 | 2351 ft, 218 kt, F0.0/G0.0 (PATH) | verified | 11 | 2.0 | fallback | 0.003 | 0.001 | replay accepted, but the replayed objective 248.14 kg (spliced behind the fallback's prefix) does not beat the verified fallbac... |
| constraints_forms | t0 | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 88 | 48.0 | improved | 0.422 | 0.031 | replay accepted |
| constraints_forms | default | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 88 | 48.3 | improved | 0.422 | 0.031 | replay accepted |
| constraints_forms | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_forms | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_forms | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_forms | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| constraints_forms | mid_cruise | 630.0 | 35000 ft, 261 kt, F0.0/G0.0 (CRUISE) | verified | 113 | 57.6 | improved | 0.075 | 0.018 | replay accepted |
| constraints_forms | at_tod | 1262.0 | 35000 ft, 261 kt, F0.0/G0.0 (PATH) | verified | 79 | 38.9 | improved | 0.101 | 0.007 | replay accepted |
| constraints_forms | mid_descent | 2410.2 | 9918 ft, 245 kt, F0.0/G0.0 (PATH) | verified | 26 | 8.5 | improved | 0.148 | 0.013 | replay accepted |
| constraints_forms | at_restricted_fix | 1454.4 | 29823 ft, 250 kt, F0.0/G0.0 (PATH) | verified | 66 | 29.6 | improved | 0.075 | 0.006 | replay accepted |
| constraints_forms | after_10k_capture | 2386.8 | 10054 ft, 245 kt, F0.0/G0.0 (PATH) | verified | 26 | 8.8 | improved | 0.182 | 0.015 | replay accepted |
| constraints_forms | flap_transit | 3560.5 | 3626 ft, 201 kt, F0.5/G0.0 (PATH) | verified | 35 | 7.5 | improved | 0.002 | 0.001 | replay accepted |
| constraints_forms | gear_transit | 3616.8 | 3396 ft, 182 kt, F2.8/G0.5 (PATH) | verified | 37 | 6.1 | improved | 0.003 | 0.003 | replay accepted |
| constraints_forms | steady_config | 3679.1 | 3177 ft, 153 kt, F4.0/G1.0 (PATH) | verified | 9 | 1.9 | improved | 0.001 | 0.001 | replay accepted |
| constraints_forms | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| constraints_forms | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| constraints_forms | before_gate_60s | 3663.9 | 3228 ft, 160 kt, F4.0/G1.0 (PATH) | verified | 9 | 1.9 | improved | 0.001 | 0.001 | replay accepted |
| constraints_soft_altitude | t0 | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | verified | 60 | 36.3 | improved | 0.718 | 0.052 | replay accepted |
| constraints_soft_altitude | default | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | verified | 60 | 36.1 | improved | 0.718 | 0.052 | replay accepted |
| constraints_soft_altitude | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_altitude | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_altitude | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_altitude | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| constraints_soft_altitude | mid_cruise | - | - | skipped | - | - | - | - | - | no settled cruise span |
| constraints_soft_altitude | at_tod | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (DESCENT) | verified | 60 | 36.1 | improved | 0.718 | 0.052 | replay accepted |
| constraints_soft_altitude | mid_descent | 1573.6 | 14950 ft, 306 kt, F0.0/G0.0 (PATH) | verified | 42 | 18.4 | improved | 0.009 | 0.000 | replay accepted |
| constraints_soft_altitude | at_restricted_fix | 216.6 | 17203 ft, 300 kt, F0.0/G0.0 (DESCENT) | verified | 42 | 25.4 | improved | 0.017 | 0.027 | replay accepted |
| constraints_soft_altitude | after_10k_capture | 2890.2 | 9979 ft, 244 kt, F0.0/G0.0 (PATH) | verified | 72 | 14.1 | improved | 0.002 | 0.002 | replay accepted |
| constraints_soft_altitude | flap_transit | 3149.1 | 5860 ft, 210 kt, F0.5/G0.0 (PATH) | verified | 49 | 10.4 | improved | 0.000 | 0.001 | replay accepted |
| constraints_soft_altitude | gear_transit | 3225.4 | 5182 ft, 181 kt, F2.8/G0.5 (PATH) | verified | 38 | 6.9 | improved | 0.000 | 0.000 | replay accepted |
| constraints_soft_altitude | steady_config | 3308.4 | 3836 ft, 151 kt, F4.0/G1.0 (PATH) | verified | 13 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| constraints_soft_altitude | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| constraints_soft_altitude | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| constraints_soft_altitude | before_gate_60s | 3317.9 | 3686 ft, 149 kt, F4.0/G1.0 (PATH) | verified | 9 | 2.0 | improved | 0.000 | 0.001 | replay accepted |
| constraints_soft_rta | t0 | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 73 | 36.1 | fallback | 0.028 | 0.019 | replay accepted, but the replayed objective 37090.6 kg does not beat the verified fallback's 36883.4 kg by the tie tolerance 5 kg |
| constraints_soft_rta | default | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 73 | 36.0 | fallback | 0.028 | 0.019 | replay accepted, but the replayed objective 37090.6 kg does not beat the verified fallback's 36883.4 kg by the tie tolerance 5 kg |
| constraints_soft_rta | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_rta | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_rta | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| constraints_soft_rta | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| constraints_soft_rta | mid_cruise | 890.0 | 35000 ft, 272 kt, F0.0/G0.0 (CRUISE) | verified | 80 | 35.8 | improved | 0.019 | 0.010 | replay accepted |
| constraints_soft_rta | at_tod | 1782.8 | 35000 ft, 272 kt, F0.0/G0.0 (PATH) | verified | 70 | 26.2 | improved | 0.174 | 0.023 | replay accepted |
| constraints_soft_rta | mid_descent | 2432.9 | 17867 ft, 246 kt, F0.0/G0.0 (PATH) | verified | 55 | 14.4 | improved | 0.004 | 0.002 | replay accepted |
| constraints_soft_rta | at_restricted_fix | 1383.9 | 35000 ft, 272 kt, F0.0/G0.0 (CRUISE) | verified | 62 | 26.1 | improved | 0.096 | 0.015 | replay accepted |
| constraints_soft_rta | after_10k_capture | 2790.7 | 9981 ft, 239 kt, F0.0/G0.0 (PATH) | verified | 47 | 10.4 | improved | 0.002 | 0.002 | replay accepted |
| constraints_soft_rta | flap_transit | 3085.0 | 5529 ft, 199 kt, F0.5/G0.0 (PATH) | verified | 49 | 10.7 | improved | 0.001 | 0.001 | replay accepted |
| constraints_soft_rta | gear_transit | 3140.7 | 5070 ft, 182 kt, F2.8/G0.5 (PATH) | verified | 30 | 6.3 | improved | 0.000 | 0.000 | replay accepted |
| constraints_soft_rta | steady_config | 3232.1 | 3889 ft, 141 kt, F4.0/G1.0 (PATH) | verified | 13 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| constraints_soft_rta | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| constraints_soft_rta | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| constraints_soft_rta | before_gate_60s | 3249.5 | 3642 ft, 137 kt, F4.0/G1.0 (PATH) | verified | 10 | 2.0 | improved | 0.000 | 0.001 | replay accepted |
| legs_inline_friendly | t0 | 0.0 | 134 ft, 220 kt, F0.0/G0.0 (CLIMB) | verified | 27 | 13.1 | improved | 0.126 | 0.025 | replay accepted |
| legs_inline_friendly | default | 243.9 | 14991 ft, 258 kt, F0.0/G0.0 (CRUISE) | verified | 19 | 8.6 | improved | 0.031 | 0.004 | replay accepted |
| legs_inline_friendly | climb_25 | 48.0 | 3851 ft, 234 kt, F0.0/G0.0 (CLIMB) | verified | 34 | 14.9 | improved | 0.301 | 0.031 | replay accepted |
| legs_inline_friendly | climb_50 | 93.1 | 7567 ft, 227 kt, F0.0/G0.0 (CLIMB) | verified | 21 | 10.3 | improved | 0.040 | 0.007 | replay accepted |
| legs_inline_friendly | climb_75 | 146.2 | 11284 ft, 228 kt, F0.0/G0.0 (CLIMB) | verified | 28 | 12.0 | improved | 0.105 | 0.008 | replay accepted |
| legs_inline_friendly | cruise_capture | 191.9 | 14123 ft, 228 kt, F0.0/G0.0 (CRUISE) | verified | 20 | 9.6 | improved | 0.011 | 0.002 | replay accepted |
| legs_inline_friendly | mid_cruise | 647.0 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | verified | 19 | 6.1 | improved | 0.022 | 0.002 | replay accepted |
| legs_inline_friendly | at_tod | - | - | skipped | - | - | - | - | - | no top of descent |
| legs_inline_friendly | mid_descent | - | - | skipped | - | - | - | - | - | no descent |
| legs_inline_friendly | at_restricted_fix | 866.1 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | verified | 12 | 2.1 | improved | 0.004 | 0.001 | replay accepted |
| legs_inline_friendly | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| legs_inline_friendly | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| legs_inline_friendly | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| legs_inline_friendly | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| legs_inline_friendly | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| legs_inline_friendly | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| legs_inline_friendly | before_gate_60s | 1008.2 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | verified | 8 | 2.0 | improved | 0.002 | 0.000 | replay accepted |
| partial_climb | t0 | 0.0 | 5086 ft, 240 kt, F0.0/G0.0 (CLIMB) | verified | 61 | 22.9 | improved | 0.223 | 0.147 | replay accepted |
| partial_climb | default | 1144.2 | 34990 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 18 | 6.1 | fallback | 0.032 | 0.005 | replay accepted, but the replayed objective 2041.68 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_climb | climb_25 | 109.4 | 12564 ft, 260 kt, F0.0/G0.0 (CLIMB) | verified | 19 | 9.2 | improved | 0.089 | 0.019 | replay accepted |
| partial_climb | climb_50 | 617.3 | 20043 ft, 288 kt, F0.0/G0.0 (CLIMB) | verified | 42 | 12.4 | improved | 0.166 | 0.090 | replay accepted |
| partial_climb | climb_75 | 835.2 | 27521 ft, 289 kt, F0.0/G0.0 (CLIMB) | verified | 38 | 10.5 | improved | 0.149 | 0.039 | replay accepted |
| partial_climb | cruise_capture | 1104.2 | 34669 ft, 252 kt, F0.0/G0.0 (CRUISE) | verified | 17 | 6.3 | fallback | 0.030 | 0.006 | replay accepted, but the replayed objective 2041.8 kg (spliced behind the fallback's prefix) does not beat the verified fallbac... |
| partial_climb | mid_cruise | 2034.3 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 5 | 2.1 | fallback | 0.005 | 0.007 | replay accepted, but the replayed objective 2041.66 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_climb | at_tod | - | - | skipped | - | - | - | - | - | no top of descent |
| partial_climb | mid_descent | - | - | skipped | - | - | - | - | - | no descent |
| partial_climb | at_restricted_fix | 516.7 | 15000 ft, 290 kt, F0.0/G0.0 (CLIMB) | verified | 68 | 19.2 | improved | 0.089 | 0.016 | replay accepted |
| partial_climb | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| partial_climb | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| partial_climb | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| partial_climb | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| partial_climb | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| partial_climb | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| partial_climb | before_gate_60s | 2885.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 6 | 2.0 | fallback | 0.000 | 0.001 | replay accepted, but the replayed objective 2041.66 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_climb_gate | t0 | 0.0 | 1588 ft, 220 kt, F0.0/G0.0 (CLIMB) | verified | 29 | 6.3 | improved | 0.015 | 0.010 | replay accepted |
| partial_climb_gate | default | 0.0 | 1588 ft, 220 kt, F0.0/G0.0 (CLIMB) | verified | 29 | 6.4 | improved | 0.015 | 0.010 | replay accepted |
| partial_climb_gate | climb_25 | 76.0 | 7086 ft, 242 kt, F0.0/G0.0 (CLIMB) | verified | 40 | 6.5 | improved | 0.035 | 0.001 | replay accepted |
| partial_climb_gate | climb_50 | 163.0 | 12585 ft, 259 kt, F0.0/G0.0 (CLIMB) | verified | 19 | 4.8 | improved | 0.026 | 0.005 | replay accepted |
| partial_climb_gate | climb_75 | 259.8 | 18083 ft, 253 kt, F0.0/G0.0 (CLIMB) | verified | 13 | 2.3 | improved | 0.000 | 0.000 | replay accepted |
| partial_climb_gate | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| partial_climb_gate | mid_cruise | - | - | skipped | - | - | - | - | - | no settled cruise span |
| partial_climb_gate | at_tod | - | - | skipped | - | - | - | - | - | no top of descent |
| partial_climb_gate | mid_descent | - | - | skipped | - | - | - | - | - | no descent |
| partial_climb_gate | at_restricted_fix | 230.1 | 16961 ft, 241 kt, F0.0/G0.0 (CLIMB) | verified | 15 | 4.2 | improved | 0.029 | 0.004 | replay accepted |
| partial_climb_gate | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| partial_climb_gate | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| partial_climb_gate | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| partial_climb_gate | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| partial_climb_gate | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| partial_climb_gate | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| partial_climb_gate | before_gate_60s | 350.6 | 21320 ft, 278 kt, F0.0/G0.0 (CLIMB) | verified | 13 | 2.1 | improved | 0.000 | 0.000 | replay accepted |
| partial_descent | t0 | 0.0 | 24000 ft, 290 kt, F0.0/G0.0 (CRUISE) | verified | 146 | 57.0 | improved | 0.114 | 0.005 | replay accepted |
| partial_descent | default | 0.0 | 24000 ft, 290 kt, F0.0/G0.0 (CRUISE) | verified | 146 | 56.7 | improved | 0.114 | 0.005 | replay accepted |
| partial_descent | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_descent | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_descent | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_descent | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| partial_descent | mid_cruise | 887.5 | 24000 ft, 287 kt, F0.0/G0.0 (CRUISE) | verified | 46 | 19.1 | improved | 0.065 | 0.017 | replay accepted |
| partial_descent | at_tod | 1772.5 | 24000 ft, 290 kt, F0.0/G0.0 (PATH) | verified | 88 | 23.4 | improved | 0.004 | 0.002 | replay accepted |
| partial_descent | mid_descent | 2194.5 | 13390 ft, 249 kt, F0.0/G0.0 (PATH) | verified | 112 | 23.3 | improved | 0.003 | 0.002 | replay accepted |
| partial_descent | at_restricted_fix | 927.6 | 24000 ft, 278 kt, F0.0/G0.0 (CRUISE) | verified | 46 | 19.1 | improved | 0.021 | 0.004 | replay accepted |
| partial_descent | after_10k_capture | 2350.6 | 9975 ft, 242 kt, F0.0/G0.0 (PATH) | verified | 71 | 14.3 | improved | 0.002 | 0.002 | replay accepted |
| partial_descent | flap_transit | 2618.6 | 5822 ft, 202 kt, F0.5/G0.0 (PATH) | verified | 40 | 9.3 | improved | 0.000 | 0.001 | replay accepted |
| partial_descent | gear_transit | 2674.2 | 5266 ft, 181 kt, F2.8/G0.5 (PATH) | verified | 26 | 6.1 | improved | 0.000 | 0.000 | replay accepted |
| partial_descent | steady_config | 2764.2 | 3968 ft, 143 kt, F4.0/G1.0 (PATH) | verified | 13 | 2.2 | improved | 0.000 | 0.000 | replay accepted |
| partial_descent | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| partial_descent | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| partial_descent | before_gate_60s | 2781.0 | 3697 ft, 141 kt, F4.0/G1.0 (PATH) | verified | 12 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| partial_hold | t0 | 0.0 | 25000 ft, 292 kt, F0.0/G0.0 (CRUISE) | verified | 52 | 49.0 | improved | 0.111 | 0.018 | replay accepted |
| partial_hold | default | 0.0 | 25000 ft, 292 kt, F0.0/G0.0 (CRUISE) | verified | 52 | 49.0 | improved | 0.111 | 0.018 | replay accepted |
| partial_hold | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_hold | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_hold | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| partial_hold | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| partial_hold | mid_cruise | 543.2 | 25000 ft, 290 kt, F0.0/G0.0 (CRUISE) | verified | 82 | 69.5 | improved | 0.138 | 0.022 | replay accepted |
| partial_hold | at_tod | 1088.3 | 25000 ft, 290 kt, F0.0/G0.0 (PATH) | verified | 50 | 46.4 | improved | 0.198 | 0.030 | replay accepted |
| partial_hold | mid_descent | 3132.4 | 14970 ft, 253 kt, F0.0/G0.0 (PATH) | verified | 43 | 16.1 | improved | 0.005 | 0.002 | replay accepted |
| partial_hold | at_restricted_fix | 1517.3 | 14970 ft, 226 kt, F0.0/G0.0 (ALT_HOLD) | verified | 64 | 50.7 | improved | 0.203 | 0.029 | replay accepted |
| partial_hold | after_10k_capture | 3805.3 | 9974 ft, 244 kt, F0.0/G0.0 (PATH) | verified | 59 | 12.3 | improved | 0.001 | 0.001 | replay accepted |
| partial_hold | flap_transit | 4043.4 | 6117 ft, 210 kt, F0.5/G0.0 (PATH) | verified | 45 | 10.2 | improved | 0.000 | 0.001 | replay accepted |
| partial_hold | gear_transit | 4117.2 | 5432 ft, 181 kt, F2.8/G0.5 (PATH) | verified | 27 | 6.2 | improved | 0.000 | 0.000 | replay accepted |
| partial_hold | steady_config | 4201.3 | 3932 ft, 152 kt, F4.0/G1.0 (PATH) | verified | 10 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| partial_hold | in_hold | 1871.4 | 14970 ft, 225 kt, F0.0/G0.0 (ALT_HOLD) | verified | 65 | 42.7 | improved | 0.138 | 0.021 | replay accepted |
| partial_hold | after_hold_exit | 2230.4 | 14970 ft, 226 kt, F0.0/G0.0 (PATH) | verified | 60 | 29.4 | improved | 0.041 | 0.008 | replay accepted |
| partial_hold | before_gate_60s | 4212.0 | 3742 ft, 150 kt, F4.0/G1.0 (PATH) | verified | 9 | 2.0 | improved | 0.000 | 0.001 | replay accepted |
| partial_short_hop | t0 | 0.0 | 3087 ft, 240 kt, F0.0/G0.0 (CLIMB) | verified | 59 | 23.2 | improved | 0.261 | 0.035 | replay accepted |
| partial_short_hop | default | 0.0 | 3087 ft, 240 kt, F0.0/G0.0 (CLIMB) | verified | 59 | 23.1 | improved | 0.261 | 0.035 | replay accepted |
| partial_short_hop | climb_25 | 43.5 | 6361 ft, 242 kt, F0.0/G0.0 (CLIMB) | verified | 94 | 32.7 | improved | 0.219 | 0.030 | replay accepted |
| partial_short_hop | climb_50 | 88.3 | 9634 ft, 242 kt, F0.0/G0.0 (CLIMB) | verified | 52 | 19.9 | improved | 0.272 | 0.036 | replay accepted |
| partial_short_hop | climb_75 | 147.5 | 12907 ft, 265 kt, F0.0/G0.0 (CLIMB) | verified | 127 | 41.2 | improved | 0.197 | 0.029 | replay accepted |
| partial_short_hop | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| partial_short_hop | mid_cruise | - | - | skipped | - | - | - | - | - | no settled cruise span |
| partial_short_hop | at_tod | 211.1 | 16181 ft, 278 kt, F0.0/G0.0 (ALT_HOLD) | verified | 60 | 21.7 | improved | 0.078 | 0.002 | replay accepted |
| partial_short_hop | mid_descent | 745.7 | 10775 ft, 242 kt, F0.0/G0.0 (PATH) | verified | 53 | 13.7 | improved | 0.001 | 0.002 | replay accepted |
| partial_short_hop | at_restricted_fix | 605.3 | 13296 ft, 272 kt, F0.0/G0.0 (PATH) | verified | 93 | 22.9 | improved | 0.003 | 0.002 | replay accepted |
| partial_short_hop | after_10k_capture | 783.4 | 9977 ft, 243 kt, F0.0/G0.0 (PATH) | verified | 51 | 11.1 | improved | 0.001 | 0.002 | replay accepted |
| partial_short_hop | flap_transit | 1002.3 | 6449 ft, 215 kt, F0.5/G0.0 (PATH) | verified | 47 | 10.8 | improved | 0.000 | 0.000 | replay accepted |
| partial_short_hop | gear_transit | 1061.1 | 5885 ft, 196 kt, F1.8/G0.6 (PATH) | verified | 28 | 6.9 | improved | 0.000 | 0.000 | replay accepted |
| partial_short_hop | steady_config | 1180.3 | 3811 ft, 153 kt, F4.0/G1.0 (PATH) | verified | 10 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| partial_short_hop | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| partial_short_hop | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| partial_short_hop | before_gate_60s | 1185.4 | 3725 ft, 152 kt, F4.0/G1.0 (PATH) | verified | 13 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| partial_two_points | t0 | 0.0 | 12000 ft, 280 kt, F0.0/G0.0 (CLIMB) | verified | 81 | 19.9 | improved | 0.035 | 0.026 | replay accepted |
| partial_two_points | default | 680.2 | 34990 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 5 | 2.5 | fallback | 0.015 | 0.009 | replay accepted, but the replayed objective 1758.82 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_two_points | climb_25 | 103.6 | 17750 ft, 288 kt, F0.0/G0.0 (CLIMB) | verified | 52 | 13.4 | improved | 0.037 | 0.011 | replay accepted |
| partial_two_points | climb_50 | 237.8 | 23500 ft, 288 kt, F0.0/G0.0 (CLIMB) | verified | 28 | 8.5 | improved | 0.033 | 0.007 | replay accepted |
| partial_two_points | climb_75 | 433.5 | 29250 ft, 284 kt, F0.0/G0.0 (CLIMB) | verified | 20 | 6.9 | improved | 0.023 | 0.013 | replay accepted |
| partial_two_points | cruise_capture | 640.2 | 34671 ft, 252 kt, F0.0/G0.0 (CRUISE) | verified | 25 | 7.0 | fallback | 0.020 | 0.008 | replay accepted, but the replayed objective 1754.56 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_two_points | mid_cruise | 1722.2 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 5 | 2.2 | fallback | 0.006 | 0.005 | replay accepted, but the replayed objective 1758.81 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| partial_two_points | at_tod | - | - | skipped | - | - | - | - | - | no top of descent |
| partial_two_points | mid_descent | - | - | skipped | - | - | - | - | - | no descent |
| partial_two_points | at_restricted_fix | - | - | skipped | - | - | - | - | - | no intermediate restricted fix |
| partial_two_points | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| partial_two_points | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| partial_two_points | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| partial_two_points | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| partial_two_points | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| partial_two_points | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| partial_two_points | before_gate_60s | 2727.0 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 6 | 1.9 | fallback | 0.000 | 0.000 | replay accepted, but the replayed objective 1758.81 kg (spliced behind the fallback's prefix) does not beat the verified fallba... |
| sgn_han_b738 | t0 | 0.0 | 4954 ft, 245 kt, F0.0/G0.0 (CLIMB) | verified | 247 | 287.0 | improved | 0.311 | 0.920 | replay accepted |
| sgn_han_b738 | default | 831.9 | 34991 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 232 | 239.7 | improved | 0.653 | 0.548 | replay accepted |
| sgn_han_b738 | climb_25 | 121.7 | 12465 ft, 264 kt, F0.0/G0.0 (CLIMB) | verified | 265 | 307.4 | improved | 0.197 | 0.956 | replay accepted |
| sgn_han_b738 | climb_50 | 271.2 | 19977 ft, 278 kt, F0.0/G0.0 (CLIMB) | verified | 273 | 297.8 | improved | 0.634 | 1.005 | replay accepted |
| sgn_han_b738 | climb_75 | 489.3 | 27488 ft, 279 kt, F0.0/G0.0 (CLIMB) | verified | 245 | 263.8 | improved | 0.354 | 0.807 | replay accepted |
| sgn_han_b738 | cruise_capture | 791.9 | 34707 ft, 251 kt, F0.0/G0.0 (CRUISE) | verified | 186 | 201.3 | improved | 0.336 | 0.759 | replay accepted |
| sgn_han_b738 | mid_cruise | 2923.9 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 184 | 170.2 | improved | 0.694 | 0.266 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| sgn_han_b738 | at_tod | 5038.8 | 35000 ft, 250 kt, F0.0/G0.0 (PATH) | verified | 191 | 134.7 | improved | 0.596 | 0.037 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| sgn_han_b738 | mid_descent | 6003.0 | 13349 ft, 248 kt, F0.0/G0.0 (PATH) | verified | 122 | 54.1 | improved | 0.157 | 0.002 | replay accepted |
| sgn_han_b738 | at_restricted_fix | 4845.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 224 | 169.1 | improved | 0.280 | 0.134 | replay accepted |
| sgn_han_b738 | after_10k_capture | 6172.5 | 9846 ft, 244 kt, F0.0/G0.0 (PATH) | verified | 109 | 47.8 | improved | 0.043 | 0.011 | replay accepted |
| sgn_han_b738 | flap_transit | 6969.1 | 2575 ft, 203 kt, F0.6/G0.0 (PATH) | verified | 31 | 6.1 | improved | 0.000 | 0.001 | replay accepted |
| sgn_han_b738 | gear_transit | 6998.8 | 2459 ft, 194 kt, F4.0/G0.5 (PATH) | verified | 17 | 2.7 | improved | 0.000 | 0.001 | replay accepted |
| sgn_han_b738 | steady_config | 7036.8 | 2321 ft, 175 kt, F5.0/G1.0 (PATH) | verified | 9 | 1.8 | improved | 0.000 | 0.001 | replay accepted |
| sgn_han_b738 | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| sgn_han_b738 | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| sgn_han_b738 | before_gate_60s | 7011.8 | 2410 ft, 187 kt, F5.0/G1.0 (PATH) | verified | 13 | 2.1 | improved | 0.000 | 0.001 | replay accepted |
| sgn_han_b738_gfs | t0 | 0.0 | 4954 ft, 245 kt, F0.0/G0.0 (CLIMB) | verified | 262 | 388.2 | improved | 0.343 | 0.809 | replay accepted |
| sgn_han_b738_gfs | default | 871.2 | 34992 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 210 | 267.3 | improved | 0.952 | 0.676 | replay accepted |
| sgn_han_b738_gfs | climb_25 | 120.4 | 12465 ft, 263 kt, F0.0/G0.0 (CLIMB) | verified | 262 | 373.9 | improved | 0.228 | 0.856 | replay accepted |
| sgn_han_b738_gfs | climb_50 | 280.3 | 19977 ft, 278 kt, F0.0/G0.0 (CLIMB) | verified | 217 | 310.4 | improved | 0.701 | 0.628 | replay accepted |
| sgn_han_b738_gfs | climb_75 | 513.7 | 27488 ft, 279 kt, F0.0/G0.0 (CLIMB) | verified | 218 | 278.6 | improved | 0.573 | 0.523 | replay accepted |
| sgn_han_b738_gfs | cruise_capture | 831.2 | 34727 ft, 251 kt, F0.0/G0.0 (CRUISE) | verified | 244 | 324.2 | improved | 0.368 | 0.591 | replay accepted |
| sgn_han_b738_gfs | mid_cruise | 2846.8 | 35000 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 221 | 241.0 | improved | 0.312 | 0.254 | replay accepted |
| sgn_han_b738_gfs | at_tod | 4845.9 | 35000 ft, 250 kt, F0.0/G0.0 (PATH) | verified | 159 | 136.8 | improved | 0.376 | 0.104 | replay accepted (round 0; the later round was rejected: crossing-time disagreement exceeds tolerance (NB361)) |
| sgn_han_b738_gfs | mid_descent | 5822.1 | 13342 ft, 248 kt, F0.0/G0.0 (PATH) | verified | 107 | 57.7 | improved | 0.703 | 0.114 | replay accepted |
| sgn_han_b738_gfs | at_restricted_fix | 4669.7 | 35002 ft, 250 kt, F0.0/G0.0 (CRUISE) | verified | 194 | 180.4 | improved | 0.626 | 0.071 | replay accepted |
| sgn_han_b738_gfs | after_10k_capture | 5995.2 | 9852 ft, 241 kt, F0.0/G0.0 (PATH) | verified | 137 | 66.5 | improved | 0.298 | 0.057 | replay accepted |
| sgn_han_b738_gfs | flap_transit | 6800.4 | 2575 ft, 203 kt, F0.6/G0.0 (PATH) | verified | 54 | 10.4 | improved | 0.005 | 0.004 | replay accepted |
| sgn_han_b738_gfs | gear_transit | 6832.3 | 2454 ft, 194 kt, F4.0/G0.5 (PATH) | verified | 14 | 2.7 | improved | 0.017 | 0.005 | replay accepted |
| sgn_han_b738_gfs | steady_config | 6870.3 | 2319 ft, 175 kt, F5.0/G1.0 (PATH) | verified | 10 | 2.0 | improved | 0.018 | 0.004 | replay accepted |
| sgn_han_b738_gfs | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| sgn_han_b738_gfs | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| sgn_han_b738_gfs | before_gate_60s | 6845.3 | 2406 ft, 187 kt, F5.0/G1.0 (PATH) | verified | 14 | 2.1 | improved | 0.022 | 0.005 | replay accepted |
| sid_vvts_xoba1p | t0 | 0.0 | 216 ft, 220 kt, F0.0/G0.0 (CLIMB) | unsupported | 0 | 0.000 | fallback | - | - | nlp.spec.unsupported_start: fixed-path turn on SID XOBA1P[07R] #4 requires at least 24.9751 deg bank even at minimum operating ... |
| sid_vvts_xoba1p | default | 264.6 | 14992 ft, 257 kt, F0.0/G0.0 (CRUISE) | verified | 132 | 8.7 | improved | 0.025 | 0.049 | replay accepted |
| sid_vvts_xoba1p | climb_25 | 51.3 | 3912 ft, 227 kt, F0.0/G0.0 (CLIMB) | unsupported | 0 | 0.000 | fallback | - | - | nlp.spec.unsupported_start: fixed-path turn on SID XOBA1P[07R] #3 D102J requires at least 28.3382 deg bank even at minimum oper... |
| sid_vvts_xoba1p | climb_50 | 103.9 | 7608 ft, 228 kt, F0.0/G0.0 (CLIMB) | unsupported | 0 | 0.000 | fallback | - | - | nlp.spec.unsupported_start: initial state on a route turn requires 31.4632 deg bank on the fixed centerline (exceeds commanded ... |
| sid_vvts_xoba1p | climb_75 | 161.6 | 11304 ft, 228 kt, F0.0/G0.0 (CLIMB) | unsupported | 0 | 0.000 | fallback | - | - | nlp.spec.unsupported_start: initial state on a route turn requires 35.6928 deg bank on the fixed centerline (exceeds commanded ... |
| sid_vvts_xoba1p | cruise_capture | 212.6 | 14175 ft, 228 kt, F0.0/G0.0 (CRUISE) | verified | 66 | 7.8 | improved | 0.088 | 0.064 | replay accepted |
| sid_vvts_xoba1p | mid_cruise | 454.2 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | verified | 13 | 2.0 | improved | 0.000 | 0.020 | replay accepted |
| sid_vvts_xoba1p | at_tod | - | - | skipped | - | - | - | - | - | no top of descent |
| sid_vvts_xoba1p | mid_descent | - | - | skipped | - | - | - | - | - | no descent |
| sid_vvts_xoba1p | at_restricted_fix | 9.0 | 653 ft, 224 kt, F0.0/G0.0 (CLIMB) | unsupported | 0 | 0.000 | fallback | - | - | nlp.spec.unsupported_start: fixed-path turn on SID XOBA1P[07R] #3 D102J requires at least 24.8705 deg bank even at minimum oper... |
| sid_vvts_xoba1p | after_10k_capture | - | - | skipped | - | - | - | - | - | no descending 10000 ft speed-limit capture |
| sid_vvts_xoba1p | flap_transit | - | - | skipped | - | - | - | - | - | no flap transit |
| sid_vvts_xoba1p | gear_transit | - | - | skipped | - | - | - | - | - | no gear transit |
| sid_vvts_xoba1p | steady_config | - | - | skipped | - | - | - | - | - | no steady configured phase |
| sid_vvts_xoba1p | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| sid_vvts_xoba1p | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| sid_vvts_xoba1p | before_gate_60s | 604.0 | 15000 ft, 280 kt, F0.0/G0.0 (CRUISE) | verified | 8 | 1.9 | improved | 0.000 | 0.000 | replay accepted |
| vvts_n500_baom1s | t0 | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 79 | 40.7 | improved | 0.478 | 0.006 | replay accepted |
| vvts_n500_baom1s | default | 0.0 | 35000 ft, 264 kt, F0.0/G0.0 (CRUISE) | verified | 79 | 40.6 | improved | 0.478 | 0.006 | replay accepted |
| vvts_n500_baom1s | climb_25 | - | - | skipped | - | - | - | - | - | no climb phase |
| vvts_n500_baom1s | climb_50 | - | - | skipped | - | - | - | - | - | no climb phase |
| vvts_n500_baom1s | climb_75 | - | - | skipped | - | - | - | - | - | no climb phase |
| vvts_n500_baom1s | cruise_capture | - | - | skipped | - | - | - | - | - | no cruise level capture |
| vvts_n500_baom1s | mid_cruise | 1129.9 | 35000 ft, 255 kt, F0.0/G0.0 (CRUISE) | verified | 141 | 62.0 | improved | 0.096 | 0.012 | replay accepted |
| vvts_n500_baom1s | at_tod | 2261.7 | 35000 ft, 255 kt, F0.0/G0.0 (PATH) | verified | 125 | 46.4 | improved | 0.090 | 0.009 | replay accepted |
| vvts_n500_baom1s | mid_descent | 2858.9 | 18910 ft, 253 kt, F0.0/G0.0 (PATH) | verified | 130 | 37.5 | improved | 0.132 | 0.017 | replay accepted |
| vvts_n500_baom1s | at_restricted_fix | 3153.7 | 11936 ft, 253 kt, F0.0/G0.0 (PATH) | verified | 106 | 27.1 | improved | 0.136 | 0.018 | replay accepted |
| vvts_n500_baom1s | after_10k_capture | 3249.5 | 10004 ft, 248 kt, F0.0/G0.0 (PATH) | verified | 108 | 26.2 | improved | 0.175 | 0.025 | replay accepted |
| vvts_n500_baom1s | flap_transit | 3458.1 | 6468 ft, 225 kt, F0.5/G0.0 (PATH) | verified | 33 | 7.1 | improved | 0.000 | 0.000 | replay accepted |
| vvts_n500_baom1s | gear_transit | 3602.1 | 4804 ft, 181 kt, F2.8/G0.5 (PATH) | verified | 22 | 5.2 | improved | 0.000 | 0.001 | replay accepted |
| vvts_n500_baom1s | steady_config | 3661.8 | 3748 ft, 157 kt, F4.0/G1.0 (PATH) | verified | 9 | 2.1 | improved | 0.000 | 0.000 | replay accepted |
| vvts_n500_baom1s | in_hold | - | - | skipped | - | - | - | - | - | no hold |
| vvts_n500_baom1s | after_hold_exit | - | - | skipped | - | - | - | - | - | no hold exit before gate |
| vvts_n500_baom1s | before_gate_60s | 3643.3 | 4064 ft, 162 kt, F4.0/G1.0 (PATH) | verified | 12 | 2.3 | improved | 0.000 | 0.001 | replay accepted |

## Totals

- Verified: 154
- Unsupported: 5 (slow >= 1 s: 0)
- Unverified: 0
- Failed: 0
- Skipped: 96
