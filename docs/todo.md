# To do

## Software

- Weigh the printed leg parts and the body, put them into `mass` and `com` in `legs.yaml`, then rerun `tools/cad_urdf.py`.
- Check the VL53L8CX zone orientation on the nose board with `tools/check_tof.py`.
- Calibrate the AI camera (`tools/calibrate_camera.py` with a printed checkerboard): the ground projection and the ToF fusion use the datasheet 66 deg across (±3 deg), the vertical angle from the frame's shape.
- LTE on the plug-in board: run `setup.sh` with `LTE=/dev/ttyAMA4 LTE_APN=<apn>`, check how its PWRKEY pin starts it (`LTE_PWRKEY`), that 921600 baud holds without flow control (else `LTE_BAUD=460800`), then a drive over LTE with the operator page.
- On the carrier: set `imu_axes`, `mag_axes` from the board layouts and calibrate the compass in the robot; set `lidar_yaw` and `lidar_clockwise` once the LDS02RR is mounted (an object on one side shows the direction).
- Leg node on the Nucleo: bring-up steps 1–5, and 6–9 with simulated servos (`test/hil.py`, and walking as L1 among five simulated legs). Left: 6–8 with a servo on PA8 and its wiper on PA0, 9 (short CANH to CANL), 10 with a VL53L1X on PB6/PB7, XSHUT PB5. Then the same with `-DNUCLEO_CAN_PA11=ON`.
- Power node on the Nucleo: runs without the BMS and charger (reports the fault, answers CAN, saves). Left: the BQ76942 and BQ25798 themselves.
- IO MCU bring-up (link, status, motor PWM and buzzer timing checked on the Nucleo): the LDS02RR motor loop on the real motor (PWM at 30 kHz; the makerspet adapter uses about 10 kHz) and the buzzer frequency.

## Hardware

- Power board, at bring-up: scope PACK+ during pre-discharge with both side boards connected; it should be within 2 V of BAT+ before DSG closes (200 ms timeout, R214 22 Ω). Check the button wakes the board and that it stays in SHUTDOWN (about 1 µA) for an hour. BSC010N04LS stock is thin; BSC010N04LS6 (LCSC C7220836) needs its footprint checked first.
- Side board, before ordering: R233, R333 and R433 (PB0 to BUCK_EN) from 1k to 10k. With 1k, six leg cells push about 11 mA into ESTOP_N; through the power board's 100 Ω the line stays at 1.1 V and BUCK_EN at 1.4 V, over the buck's 1.07 V threshold, so the hardware e-stop doesn't hold with more than two legs. With 10k BUCK_EN drops to about 0.5 V.
- Side board: C104 (10 µF 35 V) has an 0603 footprint, the BOM lists 0805.
- Carrier: J602 (J-LIDAR) is marked DNP but the lidar plugs in there. ESTOP_N goes straight to CM5 GPIO24, so it feeds the pin while the CM5 is off: add a series resistor (10k). U205 and U207 are the same HD3SS3220 with different thermal pads (1.2 × 2.25 and 1.2 × 1.2 mm): check against the datasheet and use one.
- Camera on the carrier: if it isn't found on CAM0, try `dtoverlay=imx500,cam0`.
- Carrier layout, left as is: about 1.6 m of slow signals run through the In1 GND plane (none under a high-speed pair for more than 2 mm); many bottom test pads sit under the M.2 card, so probe them before fitting it; 65 references are hidden.
- Carrier, soldered-down LTE: a way to fit the A7670E on the board again. Its parts (the LTE sheet except J801, R809–R812 and JP801: U803, the TPS62933 block, TXS0104E, SIM holder, U.FL connectors) are excluded from the board, so only the plug-in board on J801 is built. To bring them back: include them on the board again, place the block with C802, C806 and C813 at the module's VBAT pins and U801 next to L801, route it (UART through the level shifter, USB pair, antennas), and power J801 from LTE_VBAT through JP802 if both stay.
- Carrier schematic, USB3: HD3SS3220 lane 1 (TX1, RX1) comes out mirrored against the Type-C receptacle on both ports (U205/J204, U207/J203), so both pairs cross P/N through vias; swapping P and N of TX1 and RX1 at the mux (USB3 allows it) makes them straight.
- Carrier, Ethernet: a way to fit the RJ45 again (the SDR link). Its parts (U305 MagJack, U302/U303 TPD4EUSB30, R306, R307, C301) are excluded from the board, so the four MDI pairs and the two LED lines end at the CM5 connector. To bring it back: include them on the board again, place the ESD arrays in line with the pairs and route them at 100 Ω.
- Carrier, 5 V OR-ing: with a PC on the rpiboot USB-C and the buck running, the higher source feeds the whole rail, and the buck sits at 4.99 V. Raise it to about 5.1 V (R504 75k) if a PC port ever trips.
- Body, designed in 3D Builds and still to print and try: 181 mm to the top of the lidar, 57.9 mm of belly clearance. The carrier and the power board sit side by side under a cover with 27.4 mm inside, the lidar on its roof, the LiPo crosswise behind it over the power board (out through the side after two screws). The side boards stay in the hull; the USB-C port and a 10 mm power button sit in the holes of its back wall. Measure before printing: the pack, the lidar's plugs, the camera, the button, the USB-C socket and the payload's case.
- Export the hull and the legs from Fusion (STEP, STL) into `mechanical/`; only the parts around them are there.
- Body prints: PETG, 2 mm walls, about 1 mm only where nothing loads them. M3 bites into 3.1 mm holes in light parts, captive nuts take the loaded joints. Try a block with 3.0 and 3.1 mm holes first.
- Battery case: watch the pack's temperature during the first charges, it sits over the charger. 0.5 mm to a fixed servo flange, so check that the print doesn't rub.
- Carrier, before ordering: J602 (J-LIDAR) and J605 (J-LIDARMOT) are about 0.15 mm from the edge of the CM5 cooler (56 × 41 × 12.7 mm) in the 3D model. Move them, or check with a real cooler that the plugs go in.
- Weight: about 3.4 kg estimated. Rerun `gait_report --mass` once it's weighed; sideways tripod walking is the worst case.
- Order the cables and loose parts (`hardware/README.md`); the XT60PW-M comes from TME.

## Contest

- Submission closes 2027-01-24 (no time zone given, so a day early). Judged on design 30 %, practical impact 30 %, documentation 25 % and votes 15 %, so put the project page up early and update it.
- `contest/entry.md` is the text. Still to add: board renders and photos, the 3D model, Gerbers and BOMs, a video (walking, sentinel, waking up), measured power in place of the estimates.
