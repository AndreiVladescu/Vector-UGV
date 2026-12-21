# To do

## Software

- Set materials in Fusion so the CAD masses mean something (the export is scaled by volume), then rerun `tools/cad_urdf.py` with the real total.
- Check the VL53L8CX zone orientation (`flip_x`, `flip_y` in `tof_front`) with a hand in one corner.
- Calibrate the AI camera (checkerboard): the ground projection and the ToF fusion use the datasheet 66 deg across (±3 deg), the vertical angle from the frame's shape.
- LTE on the plug-in board: run `setup.sh` with `LTE=/dev/ttyAMA4 LTE_APN=<apn>`, check how its PWRKEY pin starts it (`LTE_PWRKEY`), that 921600 baud holds without flow control (else `LTE_BAUD=460800`), then a drive over LTE with the operator page.
- On the carrier: set `imu_axes`, `mag_axes` from the board layouts and calibrate the compass in the robot; set `lidar_yaw` and `lidar_clockwise` once the LDS02RR is mounted (an object on one side shows the direction).
- Leg node on the Nucleo: steps 1–5 of the bring-up pass. Left: 6–8 with a servo on PA8 and its wiper on PA0, 9 (short CANH to CANL), 10 with a VL53L1X on PB6/PB7, XSHUT PB5. Then the same with `-DNUCLEO_CAN_PA11=ON`.
- IO MCU bring-up: the LDS02RR motor loop on the real motor (PWM at 30 kHz; the makerspet adapter uses about 10 kHz) and the buzzer frequency.

## Hardware

- J-NOSE: the carrier's J904 is numbered like the nose board's J2 (pin 1 = 3V3), mirrored against J1 and `interfaces.md` (pin 1 = LED). With the straight cable into J1, 3V3 lands on the LED pin. Fix the carrier schematic, or fit J2.
- The power board's J-CAN (J101) has no mate: a third J-CAN on the carrier, or the power board at one end of the bus (`interfaces.md`, CAN bus).
- Carrier schematic footprint fields: L501 is empty (the board has SRP7050WA-3R3M), H101–H104 don't match the board's holes. U205/U207 need a project-library footprint with the shortened exposed pad used on the board; "update footprint from library" would restore the full pad and short the vias under it.
- Power board review (`~/.cache/power-board-review/`): C303 within 1.5 mm of REGN; SW1/SW2 flared to 1 mm off the BQ25798 pads, C313/C305 closer and more GND vias under it (TI layout rules 1–3), or the charge current folds back; R211 100 Ω → 1 k (slower DSG turn-off, less spike on BAT+); R214 pre-discharge 100 Ω too weak for the side boards' 3.3 V load, measure it, then 22 Ω pulse-rated 2512; C317/C320 PMID 25 V → 35 V or 50 V; 100 nF at the BQ25798 VBUS pin; TS2 wake through PA0 (test 5 V through 4.7 MΩ into an unpowered PA0 on the Nucleo, or add a 1N4148W); R107 back-feeds GPIO22 while the CM5 is off; CYPD3177 FAULT to a spare MCU pin; C107/C207 voltage ratings; BAT− is about 3 mm wide on F.Cu between J201 and R215 (full width on In2); the 18 rotated-pad footprints, R217.1 Kelvin keep-out, via in C212's pad; mounting holes and revision silk; BSC010N04LS stock is thin (BSC010N04LS6, LCSC C7220836, check the footprint).
- Carrier layout review: In1 GND is cut into 27 pieces by signal routing (5203 of 6370 mm² left), about 115 mm of pair length has no solid reference under it, mostly USB2; GNSS_RF and LORA_ANT cross the In2 +5 V ring; many bottom test pads sit under the M.2 card; 65 references hidden; pairs not locked. Not yet compared against the CM5 IO board's fan-out and +5 V via count.
- Carrier, soldered-down LTE: a way to fit the A7670E on the board again. Its parts (the LTE sheet except J801, R809–R812 and JP801: U803, the TPS62933 block, TXS0104E, SIM holder, U.FL connectors) are excluded from the board, so only the plug-in board on J801 is built. To bring them back: include them on the board again, place the block with C802, C806 and C813 at the module's VBAT pins and U801 next to L801, route it (UART through the level shifter, USB pair, antennas), and power J801 from LTE_VBAT through JP802 if both stay.
- Carrier schematic, USB3: HD3SS3220 lane 1 (TX1, RX1) comes out mirrored against the Type-C receptacle on both ports (U205/J204, U207/J203), so both pairs cross P/N through vias; swapping P and N of TX1 and RX1 at the mux (USB3 allows it) makes them straight.
- Carrier, Ethernet: a way to fit the RJ45 again (the SDR link). Its parts (U305 MagJack, U302/U303 TPD4EUSB30, R306, R307, C301) are excluded from the board, so the four MDI pairs and the two LED lines end at the CM5 connector. To bring it back: include them on the board again, place the ESD arrays in line with the pairs and route them at 100 Ω.
- Carrier, 5 V OR-ing: with a PC on the rpiboot USB-C and the buck running, the higher source feeds the whole rail, and the buck sits at 4.99 V. Raise it to about 5.1 V (R504 75k) if a PC port ever trips.
- XT60 / XT30 aren't on Mouser: order from TME.
