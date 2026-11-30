# To do

## Software

- Set materials in Fusion so the CAD masses mean something (the export is scaled by volume), then rerun `tools/cad_urdf.py` with the real total.
- Check the VL53L8CX zone orientation (`flip_x`, `flip_y` in `tof_front`) with a hand in one corner.
- Calibrate the AI camera (checkerboard): the ground projection and the ToF fusion use the datasheet 66 deg across (±3 deg), the vertical angle from the frame's shape.
- LTE (A7670E on UART4): APN on the modem, PPP over the UART, then a drive over LTE with the operator page.
- On the carrier: set `imu_axes`, `mag_axes` from the board layouts and calibrate the compass in the robot; set `lidar_yaw` and `lidar_clockwise` once the LDS01RR is mounted (an object on one side shows the direction).
- Leg node on the Nucleo: steps 1–5 of the bring-up pass. Left: 6–8 with a servo on PA8 and its wiper on PA0, 9 (short CANH to CANL), 10 with a VL53L1X on PB6/PB7, XSHUT PB5. Then the same with `-DNUCLEO_CAN_PA11=ON`.
- IO MCU bring-up: the LDS01RR motor loop on the real motor and the buzzer frequency.

## Hardware

- J-NOSE: the carrier's J904 is numbered like the nose board's J2 (pin 1 = 3V3), mirrored against J1 and `interfaces.md` (pin 1 = LED). With the straight cable into J1, 3V3 lands on the LED pin. Fix the carrier schematic, or fit J2.
- The power board's J-CAN (J101) has no mate: a third J-CAN on the carrier, or the power board at one end of the bus (`interfaces.md`, CAN bus).
- Carrier L501 (5 V buck inductor) has no footprint: SRP7050WA-3R3M (Bourns, 3.3 µH, Isat 14 A, 7.9×7.3 mm, the side boards' L201 footprint).
- Power board review: C303 next to the REGN pin; wider SW1/SW2 copper out of the BQ25798 (3 A on 0.5 mm) and its pads against TI's land pattern; a no-pour area around R217.1 for a clean Kelvin tap; C212.2 has a via in the pad; update the 18 rotated-pad footprints (C201–C212, R201–R211) from the library and rerun DRC.
- Carrier: layout (CM5 placement and the 90/100 Ω pairs from the CM5 IO board).
- XT60 / XT30 aren't on Mouser: order from TME.
