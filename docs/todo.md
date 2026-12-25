# To do

## Software

- Weigh the printed leg parts and the body, put them into `mass` and `com` in `legs.yaml`, then rerun `tools/cad_urdf.py`.
- Check the VL53L8CX zone orientation on the nose board with `tools/check_tof.py`.
- Calibrate the AI camera (`tools/calibrate_camera.py` with a printed checkerboard): the ground projection and the ToF fusion use the datasheet 66 deg across (±3 deg), the vertical angle from the frame's shape.
- LTE on the plug-in board: run `setup.sh` with `LTE=/dev/ttyAMA4 LTE_APN=<apn>`, check how its PWRKEY pin starts it (`LTE_PWRKEY`), that 921600 baud holds without flow control (else `LTE_BAUD=460800`), then a drive over LTE with the operator page.
- On the carrier: set `imu_axes`, `mag_axes` from the board layouts and calibrate the compass in the robot; set `lidar_yaw` and `lidar_clockwise` once the LDS02RR is mounted (an object on one side shows the direction).
- SLAM on the robot: check `slam_toolbox` and `map_goal.py` CPU on the Pi 5, walk a room and compare the map with a tape measure, and see whether the knees show up in the scan (`min_laser_range` 0.3 m).
- Leg node on the Nucleo: bring-up steps 1–5, and 6–9 with simulated servos (`test/hil.py`, and walking as L1 among five simulated legs). Left: 6–8 with a servo on PA8 and its wiper on PA0, 9 (short CANH to CANL), 10 with a VL53L1X on PB6/PB7, XSHUT PB5. Then the same with `-DNUCLEO_CAN_PA11=ON`.
- Power node on the Nucleo: runs without the BMS and charger (reports the fault, answers CAN, saves). Left: the BQ76942 and BQ25798 themselves.
- IO MCU bring-up (link, status, motor PWM and buzzer timing checked on the Nucleo): the LDS02RR motor loop on the real motor (PWM at 30 kHz; the makerspet adapter uses about 10 kHz) and the buzzer frequency.

## Hardware

- Power board, at bring-up: scope PACK+ during pre-discharge with both side boards connected; it should be within 2 V of BAT+ before DSG closes (200 ms timeout, R214 22 Ω). Check the button wakes the board and that it stays in SHUTDOWN (about 1 µA) for an hour. BSC010N04LS stock is thin; BSC010N04LS6 (LCSC C7220836) needs its footprint checked first.
- Camera on the carrier: if it isn't found on CAM0, try `dtoverlay=imx500,cam0`.
- Carrier layout, left as is: about 1.6 m of slow signals run through the In1 GND plane (none under a high-speed pair for more than 2 mm); many bottom test pads sit under the M.2 card, so probe them before fitting it; 65 references are hidden.
- Carrier, soldered-down LTE: a way to fit the A7670E on the board again. Its parts (the LTE sheet except J801, R809–R812 and JP801: U803, the TPS62933 block, TXS0104E, SIM holder, U.FL connectors) are excluded from the board, so only the plug-in board on J801 is built. To bring them back: include them on the board again, place the block with C802, C806 and C813 at the module's VBAT pins and U801 next to L801, route it (UART through the level shifter, USB pair, antennas), and power J801 from LTE_VBAT through JP802 if both stay.
- Carrier schematic, USB3: HD3SS3220 lane 1 (TX1, RX1) comes out mirrored against the Type-C receptacle on both ports (U205/J204, U207/J203), so both pairs cross P/N through vias; swapping P and N of TX1 and RX1 at the mux (USB3 allows it) makes them straight.
- Carrier, Ethernet: a way to fit the RJ45 again (the SDR link). Its parts (U305 MagJack, U302/U303 TPD4EUSB30, R306, R307, C301) are excluded from the board, so the four MDI pairs and the two LED lines end at the CM5 connector. To bring it back: include them on the board again, place the ESD arrays in line with the pairs and route them at 100 Ω.
- Carrier, 5 V OR-ing: with a PC on the rpiboot USB-C and the buck running, the higher source feeds the whole rail, and the buck sits at 4.99 V. Raise it to about 5.1 V (R504 75k) if a PC port ever trips.
- Body, designed in 3D Builds and still to print and try: 183 mm to the top of the lidar, 57.9 mm of belly clearance. The carrier and the power board sit side by side under a cover with 29.4 mm inside (1.5 mm over the CM5 cooler), the lidar on its roof, the LiPo crosswise behind it over the power board (out through the side after two screws). The side boards stay in the hull; the USB-C port and a 10 mm power button sit in the holes of its back wall. Measure before printing: the pack, the lidar's plugs, the camera, the button, the USB-C socket, the payload's case, the servo horns (M3×8 needs the 4 mm arm plus at least 2.5 mm of horn), the servo tab holes and the cooler's threads.
- Fusion, legs: the knee arm's four horn holes are 2.4 mm, draw them 3.2. The hull block and the leg mount both have thread-size holes; open the leg mount's to 3.4 so the screw pulls them together. Leg A sits 2.55 mm sideways from its hull holes, legs D and F 0.7 mm sideways and 1.27 mm low.
- Pack fuse: its holder isn't in the 3D model; it has to fit in about 14 × 46 × 25 mm beside the pack's plugs.
- Export the hull and the legs from Fusion (STEP, STL) into `mechanical/`; only the parts around them are there.
- Body prints: PETG, 2 mm walls, about 1 mm only where nothing loads them. M3 bites into 3.1 mm holes in light parts, captive nuts take the loaded joints. Try a block with 3.0 and 3.1 mm holes first.
- Battery case: watch the pack's temperature during the first charges, it sits over the charger. 0.5 mm to a fixed servo flange, so check that the print doesn't rub.
- Carrier, before ordering: open the drawing of the CM5 connector (10164227-1004A1RLF, amphenol-cs.com) and compare its pads with the board: 0.2 × 0.7 mm, 1.19 to 1.89 mm from the centre line. Print the board 1:1 and lay USB201, the microSD slot and the buzzer on it.
- Carrier, before ordering: J602 (J-LIDAR) and J605 (J-LIDARMOT) are 0.15 to 0.2 mm from the edge of the CM5 cooler (56 × 41 × 12.7 mm) in the 3D model. Move them, or check with a real cooler that the plugs go in.
- Weight: about 3.4 kg estimated. Rerun `gait_report --mass` once it's weighed; sideways tripod walking is the worst case.
- Order the cables and loose parts (`hardware/README.md`); the XT60PW-M comes from TME.

## Contest

- Submission closes 2027-01-24 (no time zone given, so a day early). Judged on design 30 %, practical impact 30 %, documentation 25 % and votes 15 %, so put the project page up early and update it.
- `docs/contest/entry.md` is the text. The pictures are in `docs/img/`: `robot-*` and, for each board, `board-*` (angled, top, bottom); the connectors and some chips in them are simplified shapes. Still to add: photos, a build tutorial with photos of each step (order in `mechanical/README.md`), the 3D model, Gerbers and BOMs, a video (walking, sentinel, waking up), measured power in place of the estimates.
