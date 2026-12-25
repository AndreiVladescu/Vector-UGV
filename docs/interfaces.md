# Interfaces (board-to-board connectors & harnesses)

Draft. Freeze everything marked TBD before starting schematics.
Both ends of a cable use the same footprint and pin order.

## Overview

| ID | From → To | Connector | Carries |
|---|---|---|---|
| J-BAT | Pack → Power board | XT60 | VBAT (≈20 A peak) |
| J-BAL | Pack → Power board | JST-XH 5-pin | Cell taps C0–C4 |
| J-NTC | Pack → Power board | JST-PH 2-pin | 10k cell NTC, taped to the pack |
| J-USBC | Outside → Power board | USB-C receptacle on the board (GCT USB4125-GF-A), power only | PD charge input, 20 V, the only charge input; see below |
| J-PWRBTN | Panel → Power board | JST-PH 2-pin | momentary power button |
| J-LEGPWR (×2) | Power board → Side board | XT30 (PCB: XT30PW-M on the power board, XT30U-M upright on the side board) | VBAT (~13 A peak each) |
| J-SYSPWR | Power board → Carrier | XT30 (PCB: XT30PW-M) | VBAT; the carrier makes 5 V itself |
| J-USBDEV | Carrier ↔ laptop or Pi supply | USB-C receptacle | CM5 USB 2.0 for rpiboot; VBUS into +5 V through an ideal diode, so a Pi 27 W supply runs the carrier alone |
| J-SYSCTL | Power board ↔ Carrier | JST-XH 6-pin | the power board's control lines to the carrier; see below |
| J-CAN (×2) | Carrier ↔ side boards | JST-XH 4-pin; on the side board only J102 (out) is XH, J101 (in) is a 2.54 mm 1×04 header, glued | CANH, CANL, GND, ESTOP_N |
| J-CAN (power) | Rear side board → Power board | JST-XH 4-pin both ends, the J-CAN pinout (side board J102, power board J101) | the power MCU at the end of the bus, and ESTOP_N |
| J-SERVO (×9 per board) | Side board → servo | 2.54 mm header 1×04, three separate strips per leg 2.6 mm apart, glued | GND, V+ (6 V), PWM, POT |
| J-TOF (×3 per board) | Side board → ToF | 2.54 mm header 1×04 | 3V3, GND, SDA, SCL |
| J-SWD (per MCU) | Debug | side board: 1 mm pads for PCBite probes (SWDIO, SWCLK, NRST) plus one shared 2.54 mm 1×02 (3V3, GND) per board; carrier and power board: TC2050 | SWDIO, SWCLK, NRST, 3V3, GND |
| J-SWDREC | Carrier → any MCU | 1.27 mm 2×5 | CM5 GPIO SWD recovery |
| J-ELRS | Carrier → receiver | JST-GH 4-pin | 5 V, GND, TX, RX |
| J-LIDAR | Carrier (IO MCU) → lidar | JST-XH 4-pin | 1 TX (lidar → MCU PA1 through 1k; the pin is 5 V tolerant), 2 PWM (PB1 through 1k and JP606, bridged by default; PB1 is an input with `lidar_model` ld06/ld19, so the lidar holds its own 10 Hz; cut JP606 if one doesn't), 3 GND, 4 5 V. LD06/LD19-type lidars (TX, PWM, GND, 5 V) plug in 1:1; the LDS02RR uses pins 1, 3, 4 here and J-LIDARMOT for its motor, its end being JST-PH 2.0 |
| J-LIDARMOT | Carrier → LDS02RR motor | JST-XH 2-pin | M+ (5 V), M− (low-side FET, PWM from the IO MCU) |
| J-LTE | Carrier → A7670E board | 1x07 2.54 mm | GND, RXD, TXD, PWRKEY, VCC, GND, SLEEP; VCC is +5 V through JP801. The board's only LTE for now (the soldered-down A7670E is excluded from the board) |
| J-CONSOLE | Carrier → USB-UART | 1x03 2.54 mm | GND, TX, RX (CM5 UART0) |
| J-NOSE | Carrier → nose board | JST-GH 8-pin | see below |
| J-CAM0 | Carrier → camera | Pi camera FFC (22-pin on the carrier) | CSI to the camera screwed to the nose board |

Board-to-board cables are JST-XH (2.5 mm, horizontal headers). JST-GH stays only where the other end dictates it (ELRS receiver) and on J-NOSE.

## CAN bus

```
[120Ω] front side board (R1, L1, R2) ── J-CAN ── CARRIER (pass-through) ── J-CAN ── rear side board (L2, L3, R3) ── J-CAN (power) ── POWER BOARD [120Ω]
```

The power board is always the last one: its 120 Ω (R115) is fixed, and it plugs into the rear side board's CAN out. The other end is the front side board, with its jumper JP109 closed. JP109 on the rear one stays open. The bus and ESTOP_N need the whole chain plugged in: without the rear side board the power MCU is off the bus.

J-CAN pinout (JST-XH 4-pin):

| Pin | Signal |
|---|---|
| 1 | CANH |
| 2 | CANL |
| 3 | GND |
| 4 | ESTOP_N: pulled up on every leg cell, only ever driven low (by the power MCU's open-drain pin); a diode on each leg cell holds its servo buck's EN low while it's low |

## J-SYSCTL pinout

JST-XH 6-pin (board: S6B-XH-A-1, horizontal): power board J102, carrier J502, straight 1:1 cable. The power board's CAN goes on its own J-CAN (J101), not in this cable.

| Pin | Signal | Direction | Notes |
|---|---|---|---|
| 1 | GND | | |
| 2 | SHUTDOWN_REQ_N | power → CM5 | `gpio-shutdown` overlay: low = shut down |
| 3 | HALTED | CM5 → power | `gpio-poweroff` overlay: high once halted; 100k pull-down on the power board |
| 4 | ESTOP_N | power → all | open drain from the power MCU, pulled up on every leg cell; the carrier passes it to both J-CAN pin 4 and through 10k (R311) to CM5 GPIO24 (not read by the software; ROS gets the stop from the power board's flags on CAN) |
| 5 | 5V_EN | power → carrier | the carrier's 5 V buck EN (BUCK_EN in its schematic): pulled up on the carrier, pulled low by the power board to keep the CM5 off |
| 6 | 5V_PG | carrier → power | the 5 V buck's PG (BUCK_PG) |

## J-USBC pinout

A power-only USB-C receptacle on the power board (J301, GCT USB4125-GF-A, horizontal): VBUS and GND on two pins each, CC1 and CC2 to the CYPD3177, which needs both to negotiate 20 V. The port sits in the rectangular hole in the hull's back wall, on a short USB-C extension to J301; it has to pass CC1, CC2 and 3 A at 20 V. The VBUS TVS sits next to it.

## J-NOSE pinout

The same numbering on the carrier (J904) and on the nose board's J1 and J2, joined by a straight 1:1 JST-GH cable.

| Pin | Signal | Nose board side |
|---|---|---|
| 1 | 3V3 | VL53L8CX AVDD, 1.8 V LDO in, compass |
| 2 | GND | |
| 3 | SDA | 3.3 V side of the PCA9306; the compass sits on this side |
| 4 | SCL | as SDA |
| 5 | TOF_LPN | CM5 GPIO → BSS138 → LPn (sensor restart) |
| 6 | TOF_INT | INT → BSS138 → CM5 GPIO |
| 7 | MAG_INT | compass data ready, optional |
| 8 | LED | status LED, optional; not connected on the carrier |

The nose board has two footprints for it: J1 on the back (the one fitted) and J2 on the front, for a cable from the front instead. Only one is fitted, and either takes the same cable.

Keep the cable under ~30 cm for 1 MHz I2C.

## J-SERVO pinout

| Pin | Signal | Wire |
|---|---|---|
| 1 | GND | brown |
| 2 | V+ 6.0 V | red |
| 3 | PWM | orange |
| 4 | POT wiper | added wire (pot mod) |

## J-TOF pinout

2.54 mm header 1×04 (footprint `vector:PinHeader_1x04_P2.54mm_Vertical_Tile`), a 4-way Dupont housing on the lead, glued once it works. The pin order matches the VL53L1X breakout in use; its own pull-ups hold XSHUT high, and the firmware polls instead of using INT. PB4 and PB5 on the MCU are spare.

| Pin | Signal | Side board end |
|---|---|---|
| 1 | 3V3 | 100 nF at the connector |
| 2 | GND | |
| 3 | SDA | 2.2k pull-up to 3V3, DNP if the breakout has its own |
| 4 | SCL | 2.2k pull-up to 3V3, DNP if the breakout has its own |

## Leg ID jumpers

Each leg cell reads three solder jumpers to 3V3 as GPIOs with the internal pull-downs (bridged = 1), so the node ID comes from the board, not the firmware:

| Bit | MCU pin | Jumpers | Meaning |
|---|---|---|---|
| POS0, POS1 | PB3, PB8 | two per cell, set once on the root sheet | the cell: 01 = A, 10 = B, 11 = C, as bridged on the board from the factory; 00 = not set |
| SIDE | PB9 | JP107, one per board, shared by its three cells | open = front board, bridged = rear board |

Both boards lie across the hull facing the same way, and each cell drives the leg nearest to it (`leg_node_from_straps()` in `firmware/leg-node/src/leg_id.h`). The cells sit in the order A, C, B, and the leg names are printed next to them:

| Board | Cell A | Cell C | Cell B |
|---|---|---|---|
| Front (JP107 open) | R1, node 0x4 | L1, node 0x1 | R2, node 0x5 |
| Rear (JP107 bridged) | L2, node 0x2 | L3, node 0x3 | R3, node 0x6 |

The power board is node 0x7, fixed in its firmware. Position 00 keeps a leg off with a config fault; `leg_config.py read` shows the raw jumpers.

## CM5 GPIO allocation

| GPIO | Use |
|---|---|
| 0, 1 | ID_SD, ID_SC: spare (test pads) |
| 2, 3 | I2C1 SDA, SCL: IMU, J-NOSE |
| 4, 5 | UART2 TX, RX: IO MCU, 1 Mbaud (framing in `firmware/io-node/README.md`) |
| 6 | IMU_INT |
| 7 | GNSS_PPS (time pulse) |
| 8 | SWD recovery NRST |
| 9 | MAG_INT (J-NOSE); UART3 RX if UART3 is ever needed |
| 10, 11 | SWD recovery SWDIO, SWCLK |
| 12, 13 | UART4 TX, RX: LTE |
| 14, 15 | UART0 TX, RX: console |
| 16 | CAN_INT (MCP251863) |
| 17 | LTE_PWRKEY |
| 18, 19, 20, 21 | SPI1 CE0, MISO, MOSI, SCLK: MCP251863 (SPI0 shares pins with UART3) |
| 22 | SHUTDOWN_REQ_N (J-SYSCTL, in) |
| 23 | HALTED (J-SYSCTL, out) |
| 24 | ESTOP_N (J-SYSCTL, in) |
| 25 | TOF_INT (J-NOSE) |
| 26 | TOF_LPN (J-NOSE) |
| 27 | LTE_SLEEP |

ELRS, the lidar, the GNSS and the LoRa radio sit on the IO MCU. The nose LED on J-NOSE stays unconnected.

