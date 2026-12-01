# To do

## Software

- Set materials in Fusion so the CAD masses mean something (the export is scaled by volume), then rerun `tools/cad_urdf.py` with the real total.
- Check the VL53L8CX zone orientation (`flip_x`, `flip_y` in `tof_front`) with a hand in one corner.
- Calibrate the AI camera (checkerboard): the ground projection and the ToF fusion use the datasheet 66 deg across (±3 deg), the vertical angle from the frame's shape.
- LTE (A7670E on UART4): APN on the modem, PPP over the UART, then a drive over LTE with the operator page.
- On the carrier: set `imu_axes`, `mag_axes` from the board layouts and calibrate the compass in the robot; set `lidar_yaw` and `lidar_clockwise` once the LDS02RR is mounted (an object on one side shows the direction).
- Leg node on the Nucleo: steps 1–5 of the bring-up pass. Left: 6–8 with a servo on PA8 and its wiper on PA0, 9 (short CANH to CANL), 10 with a VL53L1X on PB6/PB7, XSHUT PB5. Then the same with `-DNUCLEO_CAN_PA11=ON`.
- IO MCU bring-up: the LDS02RR motor loop on the real motor (PWM at 30 kHz; the makerspet adapter uses about 10 kHz) and the buzzer frequency.

## Hardware

- J-NOSE: the carrier's J904 is numbered like the nose board's J2 (pin 1 = 3V3), mirrored against J1 and `interfaces.md` (pin 1 = LED). With the straight cable into J1, 3V3 lands on the LED pin. Fix the carrier schematic, or fit J2.
- The power board's J-CAN (J101) has no mate: a third J-CAN on the carrier, or the power board at one end of the bus (`interfaces.md`, CAN bus).
- Carrier L501 (5 V buck inductor) has no footprint: SRP7050WA-3R3M (Bourns, 3.3 µH, Isat 14 A, 7.9×7.3 mm, the side boards' L201 footprint).
- Power board review: C303 next to the REGN pin; wider SW1/SW2 copper out of the BQ25798 (3 A on 0.5 mm) and its pads against TI's land pattern; a no-pour area around R217.1 for a clean Kelvin tap; C212.2 has a via in the pad; update the 18 rotated-pad footprints (C201–C212, R201–R211) from the library and rerun DRC.
- Carrier layout: redo at about 85×60 mm for the compact schematic (two USB-C, bench-power USB-C with the ideal diodes, M.2 2230/2242 under the CM5, CR1220, no RJ45 or CAM1). The JLC 3313 stackup and pair geometry stay.
- Carrier, soldered-down LTE: a way to fit the A7670E on the board again. Its parts (the LTE sheet except J801, R809–R812 and JP801: U803, the TPS62933 block, TXS0104E, SIM holder, U.FL connectors) are excluded from the board, so only the plug-in board on J801 is built. To bring them back: include them on the board again, place the block with C802, C806 and C813 at the module's VBAT pins and U801 next to L801, route it (UART through the level shifter, USB pair, antennas), and power J801 from LTE_VBAT through JP802 if both stay.
- Carrier schematic, USB3: HD3SS3220 lane 1 (TX1, RX1) comes out mirrored against the Type-C receptacle on both ports (U205/J204, U207/J203), so both pairs cross P/N through vias; swapping P and N of TX1 and RX1 at the mux (USB3 allows it) makes them straight.
- Carrier, Ethernet: a way to fit the RJ45 again (the SDR link). Its parts (U305 MagJack, U302/U303 TPD4EUSB30, R306, R307, C301) are excluded from the board, so the four MDI pairs and the two LED lines end at the CM5 connector. To bring it back: include them on the board again, place the ESD arrays in line with the pairs and route them at 100 Ω.
- Carrier, 5 V OR-ing: with a PC on the rpiboot USB-C and the buck running, the higher source feeds the whole rail, and the buck sits at 4.99 V. Raise it to about 5.1 V (R504 75k) if a PC port ever trips.
- XT60 / XT30 aren't on Mouser: order from TME.
