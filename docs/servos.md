# Servo calibration

Read by `leg_config.py push`, which writes it to the legs. `wiper_mV = mid + slope × (pulse_us − 1500)`. How it was measured and what the labels mean: [Servos](https://github.com/AndreiVladescu/Vector-UGV/wiki/Servos) in the wiki.

| Joint | Label | Date | mid (mV @ 1500 µs) | slope (mV/µs) | @ 500 µs | @ 2500 µs | fit error (mV) | noise p-p (mV) | Notes |
|---|---|---|---|---|---|---|---|---|---|
| R1_coxa | A1 | 2026-09-26 | 1646 | 1.366 | 269 | 3001 | < 15 | 190–260 | linear 400–2600 µs, 90° per 1000 µs by eye |
| R1_femur | A2 | 2026-09-26 | 1565 | 1.431 | 134 | 2996 | 20 | 620–800 | same noise with pulses stopped; about 3.5× R1_coxa |
| R1_tibia | A3 | 2026-09-26 | 1591 | 1.424 | 167 | 3015 | 16 | 390–570 | 41 mV rms, 97% above 160 Hz |
| R2_coxa | B1 | 2026-09-26 | 1593 | 1.374 | 219 | 2967 | 19 | 360–470 | 4 sweeps within 19 mV; parked past the top end it read 3.22 V |
| R2_femur | B2 | 2026-09-27 | 1522 | 1.465 | 57 | 2987 | 23 | | second batch (low-resistance pot); 3 sweeps within 24 mV; only ~60 mV at 500 µs, so the pot's low end is close |
| R2_tibia | B3 | 2026-09-27 | 1553 | 1.489 | 64 | 3042 | 21 | > 700 | second batch; 3 sweeps within 29 mV; noise taken parked at 500 µs where the wiper clips at 0 V, so the real p-p is higher |
| R3_coxa | C1 | 2026-09-27 | 1572 | 1.436 | 136 | 3007 | 19 | 570 | second batch; 3 sweeps within 20 mV; noise taken parked at ~3.0 V, not clipped |
| R3_femur | C2 | 2026-09-27 | 1573 | 1.427 | 146 | 3000 | 15 | 740–860 | second batch; 3 sweeps within 19 mV; noise parked at ~2.0 V over 7 readings |
| R3_tibia | C3 | 2026-09-27 | 1524 | 1.476 | 49 | 3000 | 17 | 750–890 | second batch; 3 sweeps within 25 mV; parked at ~2.98 V the spikes reach 3.34 V, above 3.3 V (filtered out on the leg board) |
| L3_coxa | D1 | 2026-09-27 | 1538 | 1.400 | 138 | 2938 | 15 | 530–700 | second batch; 3 sweeps within 34 mV (largest spread so far, at 2500 µs) |
| L3_femur | D2 | 2026-09-27 | 1570 | 1.427 | 143 | 2997 | 16 | 430–920 | second batch; 3 sweeps within 29 mV, the top end identical (2991 mV); at ~2.98 V spikes reach 3.48 V, one 1-s window had a 1.5 V dip |
| L3_tibia | D3 | 2026-09-27 | 1524 | 1.459 | 65 | 2984 | 24 | > 630 | second batch; 4 sweeps within 25 mV; noise parked at 500 µs (~70 mV), clipped at 0 V so the real p-p is higher |
| L2_coxa | E1 | 2026-09-27 | 1541 | 1.422 | 119 | 2962 | 21 | 610–950 | second batch; 3 sweeps within 20 mV; parked at ~2.95 V one spike reached 3.44 V |
| L2_femur | E2 | 2026-09-27 | 1548 | 1.446 | 102 | 2995 | 24 | 670–750 | second batch; 3 sweeps within 25 mV; average steady at 2980 mV across 5 windows |
| L2_tibia | E3 | 2026-09-27 | 1548 | 1.400 | 148 | 2948 | 13 | 530–800 | second batch; best fit so far; 3 sweeps within 34 mV, all of that one reading at 1611 µs, the rest within 20 mV |
| L1_coxa | F1 | 2026-09-27 | 1541 | 1.466 | 74 | 3007 | 24 | > 700 | second batch; 3 sweeps within 25 mV; noise parked at 500 µs, clipped at 0 V. Resumed 8 µs below its position (with R1_coxa's calibration): ignored u 500, u 500 and a ramp to 2500, then followed |
| L1_femur | F2 | 2026-09-27 | 1542 | 1.454 | 89 | 2996 | 23 | 670–770 | second batch; 3 sweeps within 24 mV; average steady at 2980–2981 mV |
| L1_tibia | F3 | 2026-09-27 | 1584 | 1.427 | 156 | 3011 | 17 | 460–560 | second batch; 3 sweeps within 20 mV; quietest of the second batch |
