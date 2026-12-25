# V.E.C.T.O.R. spec

Versatile Edge Compute & Terrain Observation Robot. An 18-DOF hexapod built as an open research platform: a smart controller per leg on CAN, a CM5 carrier, a camera and SDR payload, and ELRS / Wi-Fi / 4G links. Entry for the PCBWay 9th Project Design Contest (Robotics), deadline 2027-01-24.

The main idea is "Sentinel Stance". The robot walks to a spot, lowers its body to the ground and cuts power to all servos. It then sits there for hours as a low-power sensor node (camera, SDR, GNSS, 4G). To get up again it powers the legs, starting each servo at the angle it actually measures, so nothing jerks.

Constraints: low budget. PCBs and stencils come from JLCPCB (their standard rules) and I assemble them myself. All mechanical parts are printed (PETG, TPU feet) and designed in Fusion 360. ICs come from Mouser.

Already on hand: CM5 (Wi-Fi, 8 GB eMMC), Pi 5 + AI HAT+ 2, 18× MG996R, AD9363 SDR (2T2R), HackRF, Pi AI Camera (IMX500), a USB camera, 18650 cells from e-scooter packs, a spot welder, GX-12 connectors, a CANable, MCP2515 modules, 2 CH32V003 dev boards.

## Boards

Four designs, five boards:

| Board | Qty | Layers | Main parts |
|---|---|---|---|
| Side board | 2 | 4 | 3 leg cells, each with STM32C092, TCAN332DR, TPS56A37 6 V buck |
| Power & BMS | 1 | 4, 2 oz | BQ7694202, BQ25798 (USB-C), STM32C092 |
| CM5 carrier | 1 | 4, impedance-controlled | CM5, 5 V buck (TPS56A37), M.2, MCP251863, STM32C092 IO MCU, LoRa, A7670E LTE and GNSS (own sheets), IMU |
| Nose board | 1 | 4 | VL53L8CX front ToF, MMC5983MA compass, Pi camera mount |

```
[120Ω] R1 ─ L1 ─ R2 ── CM5 carrier ── L2 ─ L3 ─ R3 ── power board [120Ω]      one CAN bus, 1 Mbit/s
       └ front board ┘                 └ rear board ┘

power board ──VBAT──► front and rear side board, carrier (3× XT30; the carrier makes its own 5 V)
carrier ──J-NOSE (I2C, 3V3) + CSI ribbon──► nose board
```

### Side board (×2)

The same PCB twice, one across the front of the hull and one across the rear, 87.5 × 50.7 mm. Each side board carries three independent leg cells, and the CAN bus between those cells is just traces. A leg cell has:

- **MCU:** STM32C092KCT6 (LQFP32) with a 40 MHz crystal for FDCAN (the same part as the carrier's MCP251863); the core runs from the internal 48 MHz. It has FDCAN in hardware. Pin map in `firmware/leg-node/README.md`.
- **CAN transceiver:** TCAN332DR (SOIC-8), a 3.3 V-only part.
- **Servo buck:** TPS56A37RPAR (28 V in, 10 A, 3×3 mm HotRod QFN) set to 6.0 V, switched by the MCU through EN. Three servos near stall draw about 7.5 A.
- **Current sense:** one 10 mΩ shunt and an INA181 for the whole leg. The load on each joint comes from the pot error (commanded minus measured angle).
- **Position:** the MG996R pot wiper goes into the ADC through a series resistor and RC filter (about 10k + 100 nF). Measured 15.2 mV and 11.1 µs per degree, linear over 400–2600 µs (0.13–3.14 V, about 198°), the same at 5 V and 6 V supply. No divider: the joints stay within about ±80° (≤ 2.85 V); past 3.3 V the reading just saturates and the 10k limits clamp current to well under the STM32's injection limit. Firmware treats readings above ~3.2 V as "out of range", not an angle. Resolution checked: a 12 µs (1°) step shows as a clean 10 mV change. It carries ~200 mV of spikes from the servo's own electronics, so average many samples. Always restart the PWM at the measured position: this MG996R ignores commands if the first pulse after a stop is well below where it sits.
- **PWM:** the outputs are tri-stated before power-off, otherwise the servo gets back-powered through the signal pin.
- **ToF:** a VL53L1X on its own I2C bus, so there's no address clash (2.54 mm header 1×04: 3V3, GND, SDA, SCL). The sensor sits on a breakout on the tibia, facing out in front of the leg; pinout in `interfaces.md`.
- **Protection:** a fuse or PTC per cell, an NTC at the buck, VBAT and 6 V rail sensing.
- **Leg ID:** three solder jumpers to 3V3 per cell, read as GPIOs with pull-downs: two give the cell's position on the board, one (shared by the board) front or rear. Details in `interfaces.md`.
- **SWD:** pads for debugging and recovery.

Shared on the board: an XT30 input, a low-Iq 3.3 V buck (stays on in Sentinel), CAN in/out on JST-XH, and a termination jumper, closed only on the front board.

About 24 MCU pins in total: 3 PWM, 8 ADC, 3 CAN, 1–2 oscillator, 2 ToF, 3 SWD/NRST, 3 buck control/LED. Check the fit in CubeMX before layout.

### Power & BMS board

Battery protection, USB-C charging and soft power, with a power MCU on CAN. BOM in `hardware/power-board/BOM.md`.

- **Pack:** detachable, XT60 for power plus one 5-pin JST-XH balance plug (GND, C1–C4), as on drone packs, so a store-bought 4S LiPo also fits and a hobby balance charger is a backup. The 30 A fuse sits in the pack lead. Plugging the pack in doesn't spark: the BMS FETs start open.
- **BQ7694202 battery monitor** (the 02 variant has REG1 on from the factory, which starts the MCU): two high-side FETs (BSC010N04LS), so every board keeps a common ground. Cell over- and undervoltage, overcurrent and short circuit, temperature, balancing and coulomb counting. Its pre-discharge path is the inrush limit for the side boards and the carrier.
- **BQ25798 charger, USB-C only:** single input, no input FETs. A CYPD3177 asks a PD charger for 20 V, about 60 W (2.5 h); a 5 V-only source still charges at about 15 W. Plugging USB-C in wakes the BMS. The robot's load does not go through the charger.
- **No hot-swap controllers, no 5 V buck:** VBAT goes straight from the BMS FETs to both side boards and the carrier over XT30s. The 5 V buck is on the carrier; the power board switches it with 5V_EN in J-SYSCTL.
- **Soft power:** no switch in the 20 A path. Off means the BMS is in SHUTDOWN (about 1 µA, safe for months). A press on the power button (or plugging USB-C in) wakes it through TS2; REG1 enables the 3.3 V buck for the MCU, which configures the BMS and closes the FETs. A charger alone only charges, with 5V_EN held low so the CM5 stays off. A long press, low battery or a command from ROS asks the CM5 to shut down over J-SYSCTL (`gpio-shutdown`), waits for HALTED (`gpio-poweroff`, 30 s fallback), then opens the FETs and puts the BMS in SHUTDOWN, which also removes the MCU's own supply. A clean halt matters with the CM5 on microSD.
- **E-stop, no mushroom button:** stops come from ROS, the ELRS switch or the operator page, as the e-stop flag in SYNC. The power MCU then pulls ESTOP_N low from an open-drain pin, and a diode on every leg cell holds its servo buck's EN low: servo power is gone without any leg firmware. The CM5 stays up. If the CM5 or the power MCU hangs, SYNC stops and every leg crouches and powers down on its own.
- **MCU:** an STM32C092 (node 7) configures the BMS and charger at every start (their settings live in RAM), runs the power states, keeps the state of charge and reports on CAN. See `firmware/power-node/README.md`.

### CM5 carrier

- **CM5:** CM5 Lite, 2 GB, Wi-Fi, booting from a microSD socket on the carrier (more space than eMMC). 2 GB is enough, measured on a Pi 5 2 GB: the control stack (ros2_control, gait, monitor, foxglove_bridge) in Docker uses 481 MB system-wide, leaving 1.5 GB for camera and inference; H.264 in software costs 20 % of a core at 640×360 / 15 fps.
- **M.2 M-key 2230/2242 on the single PCIe lane,** on the bottom under the CM5: kept only as an upgrade path for a Hailo accelerator. Not fitted on the prototype or the CM5 board; vision runs on the CPU.
- **5 V for the CM5:** a TPS56A37 (the side boards' servo buck, set to 5.0 V) fed with VBAT over an XT30 from the power board. EN is pulled up on the carrier and pulled low by the power board (5V_EN in J-SYSCTL); PG goes back as 5V_PG. Without a power board, 12–16.8 V on the XT30 just runs it. The rpiboot USB-C also feeds +5 V, as on the CM5 IO board (a Pi 27 W supply runs the carrier alone; CC to the CM5 for the 5 A negotiation). The two sources are OR-ed by LM74700-Q1 ideal-diode controllers with CSD17581Q3A FETs (about 20 mV at 5 A), so neither back-feeds the other, the USB host or VBAT.
- **CAN:** MCP251863 (MCP2518FD plus transceiver in one package), which shows up as `can0` through the mainline `mcp251xfd` driver. The bus passes through the carrier, with no termination on it.
- **LTE:** SIMCom A7670E on UART4, on its own sheet. On the board: a ready A7670E board on J801 (1x07 2.54 mm: GND, RXD, TXD, PWRKEY, VCC, GND, SLEEP), powered from +5 V through JP801, 1k in series on its four signals to the CM5 GPIOs; it brings its own SIM holder and antenna connectors. The soldered-down module stays on the sheet but is excluded from the board (`todo.md`): 3.8 V from a TPS62933 on VBAT, switched by the IO MCU so a hung modem can be power-cycled; nano-SIM; U.FL for LTE and GNSS; a TXS0104E for the 1.8 V UART, DTR and STATUS; PWRKEY through a transistor; the module's GNSS looped into its UART3, so NMEA comes over the AT port. With the plug-in board, the IO MCU's LTE_EN switches nothing: the board is on whenever 5 V is. The GNSS variant of the module (A7670E-LASE, check before ordering) is the second GNSS.
- **GNSS:** on its own sheet, on a UART of the IO MCU, time pulse also to a CM5 GPIO. Either a u-blox MAX-M10S soldered down (LNA and SAW filter inside, which matters because LTE band 3 uplink sits close to GPS L1; the active antenna is fed from its VCC_RF) or a ready GNSS module on a 1x04 2.54 mm header (GND, RX, TX, VCC). Two solder bridges pick the header's supply, 3.3 V closed and 5 V open by default, since many GNSS boards take either; 1k series resistors on RX/TX keep a 5 V board from driving the STM32 hard. The sheet is DNP on the prototype; the pads stay. The second GNSS is the one in the LTE module.
- **Nose board connector (J-NOSE):** 3V3 and I2C for the front sensors, plus the CSI connector for the camera ribbon. On the nose board it is J1 on the back; J2 on the front is the alternative, fitted instead of J1, same cable. An I2C header for an external compass stays as a fallback.
- **SDR:** the AD9363 on USB for now. The RJ45 (GbE, far more bandwidth than the SDR's USB 2.0) stays on the sheet, excluded from the board (`todo.md`).
- **IMU:** ST LSM6DSV16X on the CM5's I2C1, interrupt on a GPIO.
- **IO MCU:** an STM32C092, the same part as the leg cells and the power board, takes the slow serial devices off the CM5, which has only five UARTs on fixed pins. It talks to the CM5 over UART2 at 1 Mbaud and handles ELRS (CRSF, 420 kbaud), the lidar (115.2 kbaud in, motor PWM out), the GNSS and the LoRa radio, plus the ADC housekeeping (VBAT, 5 V rail, board temperature), a buzzer, and the LTE module's power switch and STATUS. That's about 35 kB/s in total, a third of the link. It also keeps the LoRa position beacon going if Linux hangs.
- **LoRa:** a telemetry link next to ELRS: robot state and GNSS position at a low rate, so the robot can be found even with Wi-Fi and LTE down. It runs on 869.525 MHz (g3 sub-band, 10 % duty cycle, SF9 / 125 kHz): the 16-byte position beacon takes 165 ms on air and goes every 30 s. The radio is a HopeRF RFM95W (SX1276, 3.3 V) soldered to the carrier on the IO MCU's SPI (DIO0 and DIO1 as interrupts), with a U.FL for the 868 MHz antenna. The Elecrow LR1262 modules on hand (STM32WLE5 with AT firmware over UART) suit the ground side: SX126x and SX127x talk to each other with the same spreading factor, bandwidth, coding rate and sync word.
- **Other connectors:**
  - 2× USB3 Type-C, one per CM5 port, each with an HD3SS3220 for the cable orientation (VBUS only while a device is attached), an AP2553 current-limit switch and TPD4EUSB30 ESD
  - CSI, 22-pin FFC: CAM0, the camera on the nose board
  - microSD socket (the CM5 Lite boots from it)
  - ELRS and lidar connectors, both on the IO MCU. The lidar is a Xiaomi LDS02RR (Neato XV-11 protocol, 115.2 kbaud, 360 points per turn; 5 V, TX 3.3 V, about 1 A peak). It has no motor driver of its own: the IO MCU drives the motor through a low-side FET and holds it at 300 rpm from the speed in its packets. Its 6-wire cable (MOT+, GND, MOT−, TX, VCC, GND) splits over J-LIDAR (JST-XH 4-pin: TX into PA1 through 1k, PWM, GND, 5 V) and J-LIDARMOT (JST-XH 2-pin: +5 V and the drain of Q602, an SI2302-TP logic-level N-FET, gate from PB1 through 1k with 100k to GND, B5819W across the motor). LD06/LD19-type lidars (TX, PWM, GND, 5 V) plug into J-LIDAR directly: with `lidar_model` set to one, the IO MCU reads 230.4 kbaud and makes PB1 an input, so pin 2 (PB1 through 1k and JP606) is left open and the lidar runs its own 10 Hz; PA1 is 5 V tolerant for lidars with a 5 V TX. ELRS gets the same supply bridges as the GNSS header, 5 V closed by default: most receivers want 5 V, some run from 3.3 V. The lidar is 5 V only and the LoRa module 3.3 V only, so they get no bridges.
  - a USB-C port for rpiboot and bench power: USB 2.0 to the CM5, VBUS into +5 V through the ideal diode, CC to the CM5
  - an nRPIBOOT solder jumper, test pads for SYNC_OUT, PMIC_ENABLE, EEPROM_nWP and USB OTG_ID, and a 1x3 2.54 mm console UART header (GND, TX, RX)
  - a fan header: 4-pin 2.54 mm footprint (5 V, PWM, GND, tach), not fitted until the fan is chosen
  - an RTC battery (CR1220)
- **SWD recovery header:** on CM5 GPIOs.
- **PCB:** 100×70 mm, 4 layers (signal / GND / GND with a +5 V island / signal), JLCPCB JLC04161H-3313 with impedance control: 0.0994 mm 3313 prepreg (εr 4.1) under each outer layer, 1.265 mm core, 1 oz outer and 0.5 oz inner copper, ENIG. That is close to the CM5 IO board's build (0.09 mm), so the pairs stay narrow at the DF40 pads. Pair geometry from a 2D field solve: 90 Ω 0.16 / 0.20 mm (USB, PCIe), 100 Ω 0.127 / 0.20 mm (CSI), 50 Ω single 0.17 mm. Vias 0.45 / 0.2 mm on the pairs and under the USB-C receptacle, 0.6 / 0.3 mm elsewhere.
- **Antennas:** all go to a printed plate on top via U.FL pigtails, with GNSS as far from LTE as possible.

CM5 UARTs: console, IO MCU, LTE; UART3 is spare. GPIO allocation in `docs/interfaces.md`.

### Nose board

A small 4-layer board in the nose cone, looking forward through an opening in the shell. It carries the sensors that need to see ahead or stay away from the power wiring:

- **VL53L8CX front ToF** (8×8 zones, up to ~4 m, 1–2 m in direct sun, 65° diagonal FoV), soldered directly: the chip is 35 RON against 150+ for a breakout. It gives measured distance to what the camera sees. The VL53L9CX (54×42 zones over MIPI CSI) was considered: far better data, but no Pi 5 / CM5 driver yet and about 8× the price, so it stays a possible upgrade.
  - Supplies: AVDD 3.3 V from the carrier (43–50 mA ranging), CORE_1V8 and IOVDD from one 1.8 V LDO (TLV75518P class, ≥ 150 mA). IOVDD can't be 3.3 V.
  - Level shifting to the CM5's 3.3 V: PCA9306 on SDA/SCL (2.2k to 1.8 V on the sensor side), a BSS138 each on LPn and INT.
  - Straps for I2C: SPI_I2C_N and NCS 47k to GND, 47k pull-ups on INT, LPn and SYNC, MISO open, RSVD1–3 and the thermal pad to GND.
  - LPn goes to a CM5 GPIO so the sensor can be restarted. Keep ST's protective film on the lens while soldering; no printed plastic in front of it, only an opening at least as wide as the exclusion cone.
- **MMC5983MA compass,** moved here from the carrier: the nose is the point furthest from the servo, buck and LTE currents. Same I2C bus (0x30, the ToF is 0x29).
- **Pi camera mount:** the camera module screws onto the nose board (standard Pi camera hole pattern), next to the ToF with parallel optical axes. That makes the camera–ToF transform fixed by the PCB instead of a printed part, so the ToF zones can be fused with the camera: each YOLO box takes its measured distance from the zones in its direction. The ribbon goes straight to the carrier's CSI connector.
- A status LED (and room for a small buzzer, a "robot about to move" warning).

The IMU stays on the carrier near the body's centre, where rotation doesn't add acceleration.

**Compass placement.** A wire carrying 10 A makes about 40 µT at 5 cm, which is close to Earth's field here (~48 µT). Fixed iron calibrates out; changing currents don't. So:
- keep it at least 5 cm from inductors, the LTE module and the fan
- no high-current copper under it
- twist all the power pairs
- use brass or nylon screws nearby
- calibrate with the servos powered

In Sentinel Stance the legs are off, so the compass is at its cleanest exactly when heading matters. While walking it gets fused with GNSS course and the gyro.

## Bus and flashing

Classic CAN at 1 Mbit/s. SYNC, commands and state for six legs at 200 Hz plus status at 50 Hz measure about 32% bus load on vcan. The message layout is in `protocol/vector.dbc`: `ID = (function << 4) | node`, nodes 1–6 are legs L1–R3, 7 is the power board.

CAN was picked over RS-485 for its hardware CRC, retransmit and arbitration. A babbling node goes bus-off on its own, and SocketCAN tooling is good. The CH32V003 was dropped because it has no CAN, only 16 KB / 2 KB of memory, and no practical way to flash it from Linux.

Every leg has a heartbeat watchdog. If the bus goes quiet, it crouches under control and then cuts its servos. A second bus wouldn't help: losing a board stops the walking anyway.

All MCUs get flashed from the CM5:
1. **Normal:** our own 7 KB CAN bootloader (CAN IDs from the leg ID, CRC-checked image, 200 ms listen window after reset); `leg_config.py flash` does one leg or all of them.
2. **Recovery:** SWD through OpenOCD's `linuxgpiod` driver on CM5 GPIOs. No ST-LINK needed.

## Power and weight

- **Pack:** one 4S LiPo, 5000 mAh, 25C or more, about 140 × 42 × 33 mm and 440 g, XT60 and a JST-XH balance plug: 74 Wh, about 59 Wh of it usable. A 20 A peak is 4C. A 10k thermistor on J-NTC touches the pack.
- **Series links:** use 0.2 mm pure nickel, doubled, or nickel-plated copper. Never nickel-plated steel.
- **Walking:** 40–70 W for the servos, 12–18 W for the rest.
- **Runtime (estimated):** 40–70 min walking, 4–6.5 h in Sentinel at 9–15 W.
- **Weight:** about 3.4 kg estimated from the CAD, payload not included (Pluto+ 340 g, HackRF 245 g, dome camera 160 g, each with the 79 g mount). With the CAD legs (femur 67.6, tibia 118.6 mm) and the stance in `legs.yaml` (108 mm reach, 100 mm hip height), `gait_report` puts the static worst case at 8.4 kg·cm per femur servo in the tripod gait forward and 9.4 sideways, 76 and 85% of the MG996R's 11 kg·cm stall; ripple and wave forward take 7.1 and 7.3, standing 3.4. With a Pluto+ on top, tripod sideways reaches 10.3 (94%), so walk in ripple or wave with a payload.
  - The reach sets the femur torque, so keep the feet close in; the frame is where to save weight.

## Software

**MCU firmware.** CubeMX generates a CMake project, built with arm-none-eabi-gcc and edited in VS Code, bare-metal on LL/HAL. Zephyr is overkill for a 1 kHz loop with a fixed CAN schedule.

The leg loop runs at 1 kHz: PWM out, ADC in, soft-start, VL53L1X read, watchdog.

**CM5 / Pi 5.** Raspberry Pi OS, with ROS 2 Jazzy in Docker. The same images run on the Pi 5 and the CM5. It's split in three:

1. **`libvector`:** plain C++ with no ROS in it (kinematics, gait, leg state machine, CAN encoding generated from the DBC). Unit-tested on the desktop.
2. **One real-time process:** the ros2_control hardware interface over SocketCAN plus the gait controller, at 200 Hz on an isolated core with SCHED_FIFO. Safety doesn't depend on its timing.
3. **Normal ROS nodes for everything else:**
   - `robot_localization` (MAX-M10S and the LTE module's GNSS, compass, IMU)
   - ToF ray mapping
   - perception
   - a link manager (ELRS > Wi-Fi > LTE; on total loss, stop and go into Sentinel)
   - BMS, teleop

**Remote access.** Tailscale on Wi-Fi and LTE. The UI is Foxglove through `foxglove_bridge`. Don't run DDS over LTE; if several hosts ever need ROS traffic, use `rmw_zenoh`.

**Vision.** The camera (CSI) runs on the host and hands raw frames to the vision container. The AI camera's IMX500 runs YOLO11n at 640×320 on the sensor over a 2:1 band of it, which is also the 1920×960 stream (15 fps; the operator page draws the detections over the video and switches between boxes, YOLO11n-seg masks and off); YOLO26n from an ONNX export with ONNX Runtime is the CPU fallback (no PyTorch on the robot; on an idle Pi 5: segmentation at 320 px 12 fps, detection at 480 px 7 fps, about 150 MB). It publishes detections and the class mask into ROS; the video goes to MediaMTX as RTSP and WebRTC, and the operator page draws the detections over it. The camera is for obstacle avoidance; position comes from GNSS or the lidar.

**Navigation.** Two ways to know where it is, picked at start: GNSS and the compass in the open, lidar SLAM indoors and near buildings, where GNSS is poor and there are walls within the lidar's 6 m.
- Position with GNSS: leg odometry and the IMU gyro fused with it in `robot_localization` (`navsat_transform` for the GNSS side).
- Position with SLAM: `slam_toolbox` matches the lidar scans, corrects the drift of legs and gyro and closes loops. It uses the IMU's gyro but no compass.
- Missions: GPS waypoints sent over LTE, or a goal on the SLAM map, with A* over the map and the obstacle grid. Both use the same small follower; Nav2 only if memory allows.
- Obstacles: a local costmap around the robot. The segmentation mask is projected onto the ground using the camera pose (leg angles plus IMU tilt); YOLO boxes give an object's distance from where their bottom edge meets the ground; the leg ToF rays add true 3D points near the feet; the nose board's VL53L8CX gives measured distance ahead, fused with the camera mounted on the same board.
- A YOLO-seg model fine-tuned for trail vs not-trail (RELLIS-3D, RUGD, own footage) comes later; COCO classes cover people, vehicles and animals first.
- The robot walks at 5–15 cm/s, so 5–10 fps of perception is enough.

**ToF on the legs.** Each sensor sits on its tibia, 51 mm below the knee, looking outward and about 10° down when standing, so it sees whatever is in front of that leg. The pot feedback gives its exact pose, and as the legs step the six rays sweep up and down over the ground ahead: steps, gaps and obstacles show up before a foot lands. It's too sparse for SLAM and weak in direct sun; that's what the lidar is for.

The cable crosses the femur and tibia joints, so route it along the femur with slack at both, and keep it short for the 400 kHz I2C.

## Development setup

- 2× NUCLEO-C092RC (ST-LINK and a CAN transceiver on board)
- my CANable on the Pi 5, flashed with candleLight so it shows up as `can0`, same as the carrier
- MCP2515 modules as a fallback:
  - their 8 MHz crystal limits them to 500 kbit/s
  - power the MCP2515 at 3.3 V, or it puts 5 V on the Pi's GPIOs
- VL53L1X and INA181 breakouts
- the CH32V003 boards, for early servo and pot tests

Bring-up order:
1. Pi 5 plus the Nucleos, with one modded servo.
2. One side board on a bench PSU.
3. The whole robot on the bench PSU.
4. The power board and the battery.
5. The CM5 carrier replaces the Pi 5.

## Plan

| Weeks (from 2026-09-28) | |
|---|---|
| 1–2 | Frame CAD and weight budget, servo and pot measurements, cell tests, leg firmware on a Nucleo, side board schematic |
| 3 | Side board rev A to fab, power board schematic, URDF and gait in sim |
| 4–5 | Power board rev A to fab, carrier schematic, print the frame |
| 6–7 | Side board bring-up, walking on the bench PSU, carrier rev A to fab |
| 8–9 | Power board bring-up, walking on battery |
| 10–11 | Carrier bring-up, rev B of everything |
| 12–14 | Sentinel and wake-up, link failover, LTE/VPN, GNSS/compass, SDR and AI demos |
| 15–17 | Field tests, write-up, video, PCBWay project page |

## Open

- Connector choices marked TBD in `interfaces.md`.
