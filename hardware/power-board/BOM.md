# Power board BOM

One board: BMS, USB-C charger, power MCU on CAN. Everything from Mouser except the XT60/XT30 (Amass, TME) and the panel button. Prices single-unit, rounded; passives rough. Start each block from TI's reference design (BQ76952EVM for the BMS, BQ25798EVM for the charger).

Parts shared with the side boards (the NTC, BAT54J) use the same MPN. Passives here are 0603 resistors and 0805 capacitors; the side boards use 0402.

## Battery management

| Qty | Part | Value / MPN | Package | ~€ | Notes |
|---|---|---|---|---|---|
| 1 | BMS | BQ7694202PFBR | TQFP-48 | 4.50 | the 02 variant boots with REG1 on at 3.3 V, which starts the MCU; I2C with CRC. Cells on VC1, VC2, VC3, VC10, VC4–VC9 shorted to VC3 |
| 2 | Pack FETs (CHG, DSG) | BSC010N04LSATMA1 | SuperSO8 | 4.00 | high side, back to back; 20 A peak. Any 40 V, ≤ 5 mΩ part would do, these have margin; from Mouser, LCSC has none |
| 1 | Pre-discharge FET | DMP3099L | SOT-23 | 0.20 | Q202 |
| 1 | Pre-discharge resistor | 22 Ω 1.5 W pulse-rated, CRCW251222R0JNEGHP (Vishay) | 2512 | 0.50 | R214, the only inrush limit for the input caps on VBAT: 0.76 A peak at 16.8 V. Into a short it takes 2.6 J before the 200 ms pre-discharge timeout |
| 1 | DSG gate resistor | 1k | 0603 | 0.01 | R211: slows the turn-off, so BAT+ doesn't spike |
| 1 | BMS supply cap | 1 µF 50 V X7R | 0805 | 0.02 | C207 |
| 1 | Coulomb counter shunt | CSS2H-2512R-1L00F (Bourns, 1 mΩ 1 %) | 2512 | 0.50 | Kelvin to SRP/SRN through 100 Ω each, 100 nF across |
| 5 | Cell tap filters | 20 Ω + 220 nF (C201–C205) | 0603 / 0805 | 0.10 | |
| 1 | Pre-discharge gate-source | 1M, 0603WAF1004T5E | 0603 | 0.01 | R210; LCSC C22935 |
| 1 | REGIN cap | 22 nF 50 V X7R, CL21B223KBANNNC | 0805 | 0.01 | C210; LCSC C1729 |
| 1 | REG18 cap | 2.2 µF 25 V X7R, CL21B225KAFNNNE | 0805 | 0.02 | C212; LCSC C19110 |
| 1 | REG0 pass transistor | BCP56-16 | SOT-223 | 0.20 | REG1 alone gives 45 mA, not enough for CAN |
| 2 | NTC | NCP18XH103F03RB | 0603 / on cable | 0.20 | cell (J-NTC, on TS1) and FETs (TS3); never on TS2. Same part as the side boards |

## Charger (USB-C only)

| Qty | Part | Value / MPN | Package | ~€ | Notes |
|---|---|---|---|---|---|
| 1 | Charger | BQ25798RQMR | VQFN-HR 4×4 | 4.50 | single input: VAC1/VAC2 tied to VBUS, ACDRV1/2 to GND (datasheet 7.3.5.2), no input FETs. PROG 17.4k: 1.5 MHz, 4S |
| 1 | Inductor | XAL5030-102MEC (1 µH) | 5×5 mm | 2.50 | Coilcraft, €2–3 at Mouser and $8.40 at LCSC |
| 1 | PD sink | CYPD3177-24LQXQ (Infineon) | QFN-24 | 1.90 | asks for 20 V, set by resistors; I2C left open (its address 0x08 is the BMS's) |
| 1 | J-USBC | USB4125-GF-A (GCT) | SMT, horizontal | 1.00 | power only, CC1 and CC2 to the CYPD3177 ([Connectors](https://github.com/AndreiVladescu/Vector-UGV/wiki/Connectors)) |
| 1 | VBUS TVS | SMBJ20A | SMB | 0.30 | |
| 1 | Charger wake | BSS138-7-F | SOT-23 | 0.10 | VBUS present pulls TS2 low |
| 2 | PMID bulk | 10 µF 35 V X5R, GRM21BR6YA106KE43L | 0805 | 0.20 | C317, C320; LCSC C162422. C107 at the 3.3 V buck is the same part |
| 3 | Hot-loop caps | 100 nF 50 V X7R | 0402 | 0.02 | C305 (SYS), C313 (PMID), C323 (VBUS), right at the charger's pins |
| 1 | REGN cap | 4.7 µF 16 V X5R | 0603 | 0.02 | C303 |
| – | Other caps | per the EVM; VBUS and PMID 10 µF 50 V (20 V PD input) | 0805 / 1206 | 1.00 | |

20 V × 3 A ≈ 60 W, about 2.5 h for the pack. A plain 5 V USB-C source still charges, at about 15 W.

## Power control

| Qty | Part | Value / MPN | Package | ~€ | Notes |
|---|---|---|---|---|---|
| 1 | Power button | momentary, panel | panel | 0.50 | to the MCU (PA0) and to BMS TS2 (wake), each through its own diode |
| 1 | Button diode, TS2 | BAT54J | SOD-323F | 0.10 | D201, anode on TS2: the USB-C wake FET doesn't read as a press; same part as the leg cells' e-stop diodes |
| 1 | Button diode, MCU | 1N4148W | SOD-123 | 0.02 | D205, anode on PA0: an unpowered MCU can't pull TS2 down and wake the BMS. Not a Schottky, its leakage would pull TS2 (4.7 MΩ) by itself |
| 1 | CM5 power cut | 2N7002 + 100k gate pull-down | SOT-23 | 0.10 | pulls the carrier's 5V_EN low; the pull-down keeps the CM5 on through an MCU reset |
| – | SHUTDOWN_REQ_N pull-up | not fitted | 0603 | – | R107: the CM5's own GPIO pull-up does it; one to this board's 3.3 V would feed the CM5 while it is off |
| 1 | ESTOP_N series resistor | 100 Ω | 0603 | 0.01 | MCU open-drain pin straight onto ESTOP_N; no buffer, no mushroom button |

## 3.3 V, MCU and CAN

| Qty | Part | Value / MPN | Package | ~€ | Notes |
|---|---|---|---|---|---|
| 1 | 3.3 V buck | TPS62933DRLR + the side boards' inductor and caps | SOT-583 | 1.50 | EN from BMS REG1 |
| 1 | REG1 pull-down | 100k, 0603WAF1003T5E | 0603 | 0.01 | R114, EN to GND: holds EN low against its internal pull-up current when REG1 is off in SHUTDOWN; LCSC C25803 |
| 1 | MCU | STM32C092KCT6 | LQFP32 | 2.10 | node 7 |
| 1 | Crystal + load caps | K2B400001210 (KYX, 40 MHz, CL 12 pF) + 2× 18 pF C0G | 2016 | 0.20 | FDCAN needs it; as the side boards |
| 1 | CAN transceiver | TCAN332DR | SOIC-8 | 2.15 | the end of the bus |
| 1 | CAN termination | 120 Ω | 0603 | 0.01 | R115, always fitted |
| 1 | CAN ESD | NUP2105LT1G | SOT-23 | 0.15 | |
| 2 | I2C pull-ups | 2.2k, 0603WAF2201T5E | 0603 | 0.02 | R109, R110, fitted; BMS and charger share the bus; LCSC C4190 |
| 1 | HALTED pull-down | 100k | 0603 | 0.01 | |
| 1 | LED + resistor | as the side boards | 0805 / 0603 | 0.05 | |
| – | SWD | TC2050 footprint | PCB | – | |

## Protection and connectors

| Qty | Part | Value / MPN | Package | ~€ | Notes |
|---|---|---|---|---|---|
| 1 | Pack TVS | SMBJ18A | SMB | 0.30 | D202, unidirectional, cathode on PACK+; after the pack FETs; same as the side boards (TPS56A37 is 32 V abs max); LCSC C10212 |
| 1 | Pack input TVS | SMBJ18A | SMB | 0.30 | D208 on the back, BAT+ to BAT-: takes the overshoot when the pack is plugged in or cut off under load |
| 1 | 3.3 V buck input resistor | 4.7 Ω 0.5 W, HP06W2F470KT5E (UNI-ROYAL) | 1206 | 0.05 | R116: with the TVS it keeps the buck under its 32 V abs max at plug-in; LCSC C414936 |
| 2 | Gate clamps | 16 V Zener, MMSZ5246BS-7-F (Diodes Inc.) | SOD-323 | 0.10 | D206 on Q201, D207 on Q203: the pack FETs take ±20 V gate to source; LCSC C151819 |
| 1 | Main fuse | Littelfuse ATO 30 A + FHAC inline holder | cable | 3.00 | in the pack lead |
| 1 | Bulk cap | 100 µF 35 V, the side boards' part | SMD | 0.60 | |
| 1 | Pack | XT60PW-M (Amass) | TH | 0.70 | TME; the pack keeps the hooded half |
| 1 | Balance | B5B-XH-A (JST) | TH | 0.20 | one 5-pin plug with all taps, as on drone packs: GND, C1, C2, C3, C4 |
| 1 | Cell NTC | B2B-PH-K-S (JST) | TH | 0.10 | 10k thermistor taped to the pack |
| 1 | Power button | B2B-PH-K-S (JST) | TH | 0.10 | |
| 3 | Sides, carrier | XT30PW-M (Amass) | TH | 1.50 | VBAT to both side boards and the carrier; TME |
| 1 | J-SYSCTL | S6B-XH-A-1 (JST) | TH, horizontal | 0.25 | J102: ESTOP_N and the CM5 control lines to the carrier ([Connectors](https://github.com/AndreiVladescu/Vector-UGV/wiki/Connectors)) |
| 1 | J-CAN | S4B-XH-A-1 (JST) | TH, horizontal | 0.20 | J101: from the rear side board's J102, plus ESTOP_N |
| 4 | Mounting | M2.5 | – | 0.10 | H101, H102 on the left edge, H103, H104 on the two tabs on the right |

About **€35** in parts, plus the PCB (4 layers, 2 oz).
