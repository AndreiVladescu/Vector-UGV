# Hardware

One KiCad project per board: `side-board/`, `power-board/`, `carrier-cm5/`, `nose-board/`. The lib tables in each point to the shared library in `lib/`, so custom symbols and footprints go there.

- Connector pinouts come from `docs/interfaces.md`. Use the same footprint and pin order on both ends of a cable.
- Side board: draw the leg cell as one hierarchical sheet, use it three times, and copy the layout with KiCad's multichannel tools.
- Tag each fabbed revision (`side-board-revA`) and put the revision and git hash on the silkscreen. Gerbers, BOM and pick-and-place go in `<board>/production/<rev>/`.
- Hand assembly: 0402 minimum, one side where possible, test points and 0 Ω links on every rail.


`BOM_LCSC.csv` is a second way to buy the main parts for one robot: LCSC part numbers, quantities, prices and stock checked on 2026-10-08, and where each part is cheaper (LCSC, Mouser or TME). It loads straight into LCSC's BOM tool. Passives aren't in it yet.

## Cables and loose parts

For one robot, counted from the schematics. Signal cables are 26 AWG; the pack lead and the three XT30 cables carry 13–20 A and need 14 and 16 AWG silicone wire. Pin orders are in `docs/interfaces.md`.

| Cable | Qty | Ends |
|---|---|---|
| Pack lead | 1 | XT60 female, 30 A fuse in the lead |
| Balance lead | 1 | the pack's own XHP-5, extended to J-BAL |
| VBAT to side boards and carrier | 3 | XT30U-F on both ends |
| J-SYSCTL | 1 | XHP-6 both ends |
| CAN, carrier to each side board | 2 | XHP-4, 1×4 Dupont |
| CAN, rear side board to power board | 1 | XHP-4 both ends |
| Servo | 18 | 1×4 Dupont: move the servo's three contacts over and add the wiper |
| Leg ToF | 6 | 1×4 Dupont on the board, soldered or Dupont on the breakout |
| Lidar | 1 | XHP-4 (data, 5 V) and XHP-2 (motor), the lidar's own plugs on the other end |
| J-NOSE | 1 | GHR-08V-S both ends, straight, under 30 cm; 28 AWG PVC, since GH contacts take insulation up to 1.0 mm and 26 AWG silicone is 1.3–1.5 mm |
| ELRS receiver | 1 | GHR-04V-S, soldered to the receiver |
| Cell NTC, power button | 2 | PHR-2 |
| LTE board | 1 | 1×7 Dupont |

Lengths in the 3D model, plug to plug: VBAT cables 62–99 mm, pack lead 174, J-SYSCTL 128, CAN 115–174, lidar 185–194, leg bundles 413–450. Cut the leg bundles long and trim them with the leg moved through its whole range; each joint needs about 55 mm of loose lead between the ties on either side.

| To buy | Qty (with spares) |
|---|---|
| XT60 female, XT30U-F | 1 (2), 6 (8) |
| JST XHP-2 / -4 / -5 / -6 | 1 / 5 / 1 / 2 (double) |
| JST SXH-001T-P0.6 contacts | 39 (60) |
| Dupont 1×4 housings, female contacts | 26 (32), 74 (100) |
| JST GHR-08V-S, GHR-04V-S with crimped 28 AWG PVC leads | 2, 1 |
| JST PHR-2 with leads | 2 |
| CR1220 for the carrier's clock | 1 |
| 868 MHz and GNSS antennas with U.FL | 1 each |
| 2.4/5 GHz antenna with U.FL, for the CM5's own connector | 1: the module's built-in antenna sits under the cooler and the cover; `setup.sh` switches it over (`dtparam=ant2`) |
| Zip ties, 2.5 mm, black | 93 (150) |
| Black braided sleeve, 6 mm | 2.1 m (3 m), over the leg bundles outside the body |
| M3×6 / ×8 / ×10 button head | 22 / 95 / 64 (30 / 110 / 75); the hip bracket's heads at most 1.7 mm high |
| M3×12 / ×16 / ×25 button head | 7 / 73 / 6 (10 / 85 / 8) |
| M3×8 / ×12 countersunk | 16 / 2 (20 / 4) |
| M3×10 set screw | 6 (8) |
| M3 nuts, washers | 49 (60), 26 (35) |
| M2.5×16, M2.5 washers 6 × 0.5 mm | 36 (45), 72 (90) |
| M2×8 countersunk with nuts | 12 (15): leg distance sensors |
| ST2.2×9.5 self-tapping | 72 (90): servo tabs; measure a real tab first |
| M2.5×6 button head and M2.5 heat-set inserts | 7: carrier 4, power board 3 |
| M2.5×10 with 4.0 mm nylon spacers | 4: CM5; the spacers match the connector's 4 mm stack, which leaves 2.5 mm under the module |
| M2×6 with nuts, M2×4 self-tapping | 4, 2: camera, nose board |
| Module mount | 4 hex standoffs 30 mm F-F, 4 of 25 mm M-F, 4 set screws M3×16, 4 washers, 4 nuts, 4 countersunk M3×10, and 4 more for each module |

The screws are for the whole robot without the module mount; the 18 servo centre screws come with the servos. Where each one goes is in `mechanical/README.md`.

## Connecting the pack

XT60 first, then the balance plug; to unplug, the balance plug first. With only the balance plug in, the sense leads would carry the board's current. Before the first time, check with a meter that the balance plug's black wire lands on the J202 pin marked B- and that the taps rise by one cell each toward 4S+.

## Power rails

Currents and loads are in `docs/power-budget.md`. No 5 V on the side boards: the CAN transceivers are 3.3 V parts (TI TCAN332DR).

```
PACK 4S LiPo 5000 mAh (13.2–16.8 V)
│
└─ POWER BOARD ── BQ7694202 high-side FETs ── VBAT        (charging: BQ25798, USB-C PD 20 V)
   │
   ├─ XT30 ── VBAT ──► FRONT SIDE BOARD
   │                     ├─ TPS56A37 ── 6V0_LEG1 ── 3× MG996R (+ pots)
   │                     ├─ TPS56A37 ── 6V0_LEG2 ── 3× MG996R (+ pots)
   │                     ├─ TPS56A37 ── 6V0_LEG3 ── 3× MG996R (+ pots)
   │                     └─ TPS62933 ── 3V3 ── 3× STM32C092, 3× CAN transceiver, 3× VL53L1X, 3× INA181
   │
   ├─ XT30 ── VBAT ──► REAR SIDE BOARD   (the same)
   │
   ├─ XT30 ── VBAT ──► CARRIER
   │                     └─ TPS56A37 ── 5V ── 2× USB-C, fan, lidar, plug-in A7670E board
   │                                          ├─ CM5 ── 3V3 (its own output) ── IO MCU, CAN, LoRa, IMU, nose board
   │                                          └─ AP3441 ── 3V3_M2 ── M.2
   │
   └─ TPS62933 ── 3V3 ── STM32C092, CAN transceiver
```

3.3 V is made locally on each side board, not sent over the CAN harness: the STM32C0 ADC uses VDD as its reference, so a remote 3.3 V would put servo current noise on the pot and current readings, and a short on one side would take down the other.
