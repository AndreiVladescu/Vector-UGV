# Mechanical

The hull and the legs are designed in Fusion 360, the parts around them (cover, battery case, lidar case, nose, module mounts, cable holders) in 3D Builds. This folder holds the exports:
- `cad/fusion/`: `.f3z` archives
- `cad/step/`: assembly and parts
- `cad/pcb/`: board outlines (DXF, Fusion to KiCad) and board STEPs (KiCad to Fusion)
- `stl/`: named `<part>_<material>_x<qty>.stl`
- `harness/`: cable drawings

Board outline loop: sketch the outline and holes on the body in Fusion, export DXF, import to KiCad Edge.Cuts. After layout, export STEP back and check fit through the full leg range.

The free Fusion licence allows 10 editable documents, so keep most parts as internal components of one assembly. Keep leg lengths as user parameters, since the same numbers go in the URDF.

## Printing

The STLs lie the way they print, without supports: PETG, 0.4 mm nozzle, 4 walls, 40 % infill (25 % for the cover and nose pod). Walls are 2 mm where they carry load and at least 1.15 mm elsewhere, so turn on thin-wall or variable line width. The largest, the mounting plate, is 191 × 111 mm.

- M3 screws bite into the 3.1 mm holes; loaded joints take captive M3 nuts, pressed in before assembly. The boards sit on M2.5 heat-set inserts.
- `side_tray`: one under each side board, screwed to the hull floor from below.
- `lead_stand_L1` to `_R3` differ, one per leg; they and the tie bridges are glued on.
- `dome_*`, `module_*`: only for the module mount.
- Not printed yet. Start with `hull_cover`, a small part with four screws, and check the holes on it.

## Assembly

Before starting: solder the position wire into all 18 servos, centre every servo, drill the four horn holes in the six knee arms from 2.4 to 3.2 mm, and press the captive nuts and the M2.5 inserts in.

Each leg, six times:

| Joint | Screws |
|---|---|
| Hip brackets to each other | 3 M3×10 with nuts, 1 M3×6 |
| Bearing pins, hip and knee | 2 M3×6 and 1 M3×8, with nuts; 2 washers at the knee |
| Horns to the arms | 12 M3×8, then the servo's own centre screw in each |
| Servo tabs | 12 ST2.2×9.5 with M2.5 washers |
| Hip and thigh plates, shin block | 4 and 4 M3×16 |
| Knee bracket | 3 M3×10, 1 M3×10 set screw on the horn side, 2 M2.5×16 |
| Distance sensor | 2 M2×8 countersunk with nuts; plug its lead in first, the shell hides the socket |
| Shell and foot | 4 M2.5×16, 1 M3×25 |
| Leg to hull | 4 M3×16 from inside; press the leg to the wall while driving, both holes are thread size |

The body, in this order:

1. Hull floor blocks (12 M3×10 from below, half a turn loose), four side walls (16 M3×8 countersunk), then tighten the floor. Charging port and button in the back wall (2 M3×10).
2. Bolt the legs on.
3. Side trays (6 M3×8 with washers from below) and side boards (4 M3×6). Front board: JP109 closed, JP107 open; rear board: the opposite. Plug in the legs, VBAT and CAN.
4. Ring and mounting plate: 7 M3×12, 2 M3×12 countersunk at the front.
5. CM5 and cooler onto the carrier on the bench: 4 mm spacers, 4 M2.5×10 from below.
6. Power board: plug in its XT60 and the two side board XT30s before lowering it, they can't be reached afterwards. 3 M2.5×6.
7. Carrier: 4 M2.5×6. On its XT30 lead, plug the carrier end first; to take it apart, pull the power board end first. Then the lidar, CAN, nose, radio and camera leads.
8. Test everything on a current-limited supply before closing.
9. Battery case: 4 M3×8.
10. On the bench, lidar case onto the cover (4 M3×10), nose pod back (2 M3×10), lidar (3 M3×10, 1 M3×16). Plug the lidar in, lower the cover straight down: 3 M3×8 and 1 M3×10.
11. Camera and nose pod (2 M3×8), hull front cover (4 M3×10).
12. Battery in, XT60 first, then the balance plug; end cap with 2 M3×8.

A slim 2 mm hex driver is needed beside the CM5 and for one battery case screw. To reach the power board's plugs later, take the battery case off, undo its three screws and lift the board.
