# PLA parallel gripper — body

The fixed part of the gripper: the two rails the [jaws](../jaw/) slide in, mounted on the J4 servo with the [pinion](../pinion/) between them.

Files:
- **`Gripper_body_rail_x2.stl`**: the two rails, already oriented for printing.
- **`Gripper_body_rail_x2.3mf`**: slicer project with the settings below (ElegooSlicer 1.5.3.5, based on OrcaSlicer 2.4.2).

## What's on the plate

| Part | Qty | Size on the plate (mm) | Notes |
|---|---|---|---|
| Gripper body rail | 2 | 35.4 × 17.8 × 5.9 (height 5.9) | Both rails are one object in the project. ≈ 1.4 cm³ each |

## Printer and material

| | |
|---|---|
| Printer | Elegoo Centauri Carbon 2, 0.4 mm nozzle |
| Build plate | Cool Plate (smooth) |
| Filament | Elegoo PLA+ (flow ratio 0.98, max volumetric speed 20 mm³/s) |
| Nozzle temperature | 220 °C (first layer 220 °C) |
| Bed temperature | 35 °C (first layer 35 °C) on the Cool Plate. Use the temperature your slicer suggests for your own build plate |
| Cooling fan | 50–100 % |

## Process

Based on the system profile **0.20mm Standard @Elegoo CC2 0.4 nozzle**, with these changes: supports, first layer height, layer height, infill density, top shell layers.

| Setting | Value |
|---|---|
| Layer height | **0.10 mm** |
| First layer height | **0.10 mm** |
| Line width | 0.42 mm |
| Walls | 2 (classic wall generator, inner wall then outer wall) |
| Top shell | **3 layers**, at least 1 mm (so 10 layers at 0.10 mm), monotonic line |
| Bottom shell | **3 layers**, at least 0.6 mm (so 6 layers at 0.10 mm), monotonic |
| Sparse infill | **25%**, rectilinear |
| Supports | **On**: tree (auto), threshold angle 30°, not limited to the build plate, small overhangs ignored |
| Support gaps | Top/bottom Z 0.2 mm, XY 0.35 mm, 2 interface layers |
| Brim | Auto, 5 mm wide, 0.1 mm gap |
| Seam | Aligned |
| Elephant foot compensation | 0.1 mm |
| Hole / contour compensation | 0 / 0 mm |
| Ironing | Off |
| Speeds | Outer wall 160 mm/s, inner wall 200 mm/s, infill 200 mm/s, first layer 50 mm/s |
| Print order | By layer |

## Notes

- The bed temperature depends on the build plate: the value above is for the smooth Cool Plate used here. With another plate (textured PEI, smooth PEI, engineering plate…) pick that plate type in the slicer and use its recommended PLA temperature.
- Keep the orientation from the file: the rails lie flat on the plate.
- The fine layers keep the rail profile accurate, so the jaws slide without play.
- The `.3mf` still contains a tiny stray fragment (about 0.4 × 0.9 × 1.6 mm) next to the rails; the slicer ignores it. The `.stl` had four zero-volume fins (8 triangles) stuck to the rails, which Bambu Studio reported as non-manifold edges and reversed faces; they were removed, and the `.stl` is now clean.

## Other slicers

- **OrcaSlicer, Bambu Studio:** open the `.3mf`; geometry and settings load (you'll be asked to pick your own printer and filament profiles).
- **PrusaSlicer, Cura:** use the `.stl` and copy the values above into your profile.
