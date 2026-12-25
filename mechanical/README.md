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
- `lead_stand_leg_a` to `_f` differ, one per leg; they and the tie bridges are glued on.
- `dome_*`, `module_*`: only for the module mount.
- Not printed yet. Start with `hull_cover`, a small part with four screws, and check the holes on it.
