# PLA parallel gripper — pinion

The gear on the J4 servo output: it turns between the racks of the two [jaws](../jaw/) and moves them in opposite directions, so the fingers open and close together. It sits between the rails of the [gripper body](../body/).

Files:
- **`Gripper_pinion.stl`**: the pinion, already oriented for printing.
- **`Gripper_pinion.3mf`**: slicer project with the settings below (ElegooSlicer 1.5.3.5, based on OrcaSlicer 2.4.2).

## What's on the plate

| Part | Qty | Size on the plate (mm) | Notes |
|---|---|---|---|
| Gripper pinion | 1 | Ø 11.5 × 11.4 (height 11.4) | ≈ 0.6 cm³ |

## The part

| | |
|---|---|
| Teeth | 20, module 0.5 (pitch diameter 10 mm): 5 mm of jaw travel per radian |
| Outside diameter | 11.5 mm |
| Bottom | Socket for the servo output spline (about Ø 4.7–5.2 mm, 2 mm deep) |
| Centre | Ø 3.1 mm through hole for the M2 output screw, with a Ø 7 mm counterbore on top for the screw head and the M2 washer |

## Printer and material

| | |
|---|---|
| Printer | Elegoo Centauri Carbon 2, 0.4 mm nozzle |
| Build plate | Cool Plate (smooth) |
| Filament | Elegoo PLA+ (flow ratio 0.98, max volumetric speed 20 mm³/s) |
| Nozzle temperature | 220 °C (first layer 220 °C) |
| Bed temperature | 45 °C (first layer 45 °C) on the Cool Plate. Use the temperature your slicer suggests for your own build plate |
| Cooling fan | 50–100 % |

## Process

Based on the system profile **0.20mm Standard @Elegoo CC2 0.4 nozzle**, with these changes: bottom shell layers, supports, first layer height, layer height, infill density, top shell layers.

| Setting | Value |
|---|---|
| Layer height | **0.10 mm** |
| First layer height | **0.10 mm** |
| Line width | 0.42 mm |
| Walls | 2 (classic wall generator, inner wall then outer wall) |
| Top shell | **3 layers**, at least 1 mm (so 10 layers at 0.10 mm), monotonic line |
| Bottom shell | **5 layers**, at least 0.6 mm (so 6 layers at 0.10 mm), monotonic |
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
- Keep the orientation from the file: the pinion stands on its spline socket, so the teeth are built from walls.
- The fine 0.10 mm layers keep the small module-0.5 teeth accurate. Check that the pinion pushes fully onto the servo spline and meshes with both racks without binding.

## Other slicers

- **OrcaSlicer, Bambu Studio:** open the `.3mf`; geometry and settings load (you'll be asked to pick your own printer and filament profiles).
- **PrusaSlicer, Cura:** use the `.stl` and copy the values above into your profile.
