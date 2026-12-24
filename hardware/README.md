# Hardware

One KiCad project per board: `side-board/`, `power-board/`, `carrier-cm5/`, `nose-board/`. The lib tables in each point to the shared library in `lib/`, so custom symbols and footprints go there.

- Connector pinouts come from `docs/interfaces.md`. Use the same footprint and pin order on both ends of a cable.
- Side board: draw the leg cell as one hierarchical sheet, use it three times, and copy the layout with KiCad's multichannel tools.
- Tag each fabbed revision (`side-board-revA`) and put the revision and git hash on the silkscreen. Gerbers, BOM and pick-and-place go in `<board>/production/<rev>/`.
- Hand assembly: 0402 minimum, one side where possible, test points and 0 Ω links on every rail.


`BOM_LCSC.csv` is a second way to buy the main parts for one robot: LCSC part numbers, quantities, prices and stock checked on 2026-10-08, and where each part is cheaper (LCSC, Mouser or TME). It loads straight into LCSC's BOM tool. Passives aren't in it yet.

## Power rails

Currents and loads are in `docs/power-budget.md`. No 5 V on the side boards: the CAN transceivers are 3.3 V parts (TI TCAN332DR).

```
PACK 4S3P 18650 (12.0–16.8 V)
│
└─ POWER BOARD ── BQ7694202 high-side FETs ── VBAT        (charging: BQ25798, USB-C PD 20 V)
   │
   ├─ XT30 ── VBAT ──► SIDE BOARD L
   │                     ├─ TPS56A37 ── 6V0_LEG1 ── 3× MG996R (+ pots)
   │                     ├─ TPS56A37 ── 6V0_LEG2 ── 3× MG996R (+ pots)
   │                     ├─ TPS56A37 ── 6V0_LEG3 ── 3× MG996R (+ pots)
   │                     └─ TPS62933 ── 3V3 ── 3× STM32C092, 3× CAN transceiver, 3× VL53L1X, 3× INA181
   │
   ├─ XT30 ── VBAT ──► SIDE BOARD R   (same as L)
   │
   ├─ XT30 ── VBAT ──► CARRIER
   │                     └─ TPS56A37 ── 5V ── 2× USB-C, fan, lidar, plug-in A7670E board
   │                                          ├─ CM5 ── 3V3 (its own output) ── IO MCU, CAN, LoRa, IMU, nose board
   │                                          └─ AP3441 ── 3V3_M2 ── M.2
   │
   └─ TPS62933 ── 3V3 ── STM32C092, CAN transceiver
```

3.3 V is made locally on each side board, not sent over the CAN harness: the STM32C0 ADC uses VDD as its reference, so a remote 3.3 V would put servo current noise on the pot and current readings, and a short on one side would take down the other.
