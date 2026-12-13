# Printed parts

3D-printed parts for the RoboArm.

| File | Size (mm) | Notes |
|---|---|---|
| `Base_arrow.stl` | 90 × 90 × 24.4 | The pedestal: base plate with a box underneath for the Waveshare servo board. Replaces `Base.stl`. The board sits on four Ø1.75 mm holes, 5 mm deep, for M2 self-tapping screws, on a 37 × 28 mm pattern (same holes as the [norma-core Waveshare case](https://github.com/norma-core/norma-core/blob/main/hardware/elrobot/STL/case_for_waveshare/ws_enclosure_case.stl)). An arrow engraved in the top face points from the J1 axis to the side with the cable notch, to line up the arm. Two more holes, Ø3.1 mm and 5 mm deep, either side of the arrow, were for a centre bracket that is no longer made: they do no harm. Oriented for printing: top face on the bed, so it needs no supports |
| [`Bases/`](Bases/) | | One-piece bases with the calibration dock (Waveshare board), and a URT-2 version in progress. See the [Bases README](Bases/README.md) |
| `Base.stl` | 90 × 90 × 6.5 | Plain base plate, without the box. The other option if you don't use the pedestal |
| `Part_A_long_bar.stl` | 126.5 × 24 × 6.5 | Arm link |
| `Part_B_block.stl` | 42 × 27 × 42 | |
| `Part_C_tall_post.stl` | 24 × 38 × 87.6 | Post on a 4.8 mm flange (two touching bodies in one file) |

Except for `Base_arrow.stl`, each STL is still placed where it was on the original print plate, so import them together to get that layout back.

## Printing

- `RoboArm_A1_all_parts.3mf`: Bambu Studio project with **every printed part of the arm** on two plates, for the Bambu Lab A1 (0.4 mm nozzle) and the Textured PEI plate.
  - Plate 1, "Arm parts": pedestal, long bar, block, tall post at 0.20 mm (same settings as below). About 3 h, 80 g. To use the plain base instead, delete the pedestal in Bambu Studio and import `Base.stl` in its place.
  - Plate 2, "Gripper": the two body rails, the two jaws and the pinion at 0.10 mm layers, 2 walls, 25% infill, 5 bottom layers (the gripper settings, set on each object). About 1 h 10 min, 9 g.
    The pinion is small and stands only 11.4 mm tall, and the A1 moves the bed under it, so it can come loose near the end of the print. It gets its own settings: slower moves (outer walls and top surface at 60 mm/s, the rest at 80 mm/s instead of 200–300 mm/s) and a 5 mm brim with a 0.1 mm gap to the teeth, so the brim snaps off by hand. Clean the plate with dish soap and water before printing this one; if the pinion still comes loose, put a thin layer of glue stick under it.
- [`profiles/`](profiles/): Bambu Studio process and filament presets. Import them with File > Import > Import Configs (details in the [profiles README](profiles/README.md)).

Main settings: 0.20 mm layers, 3 walls, 15% rectilinear infill, tree supports at 30°, 5 mm outer brim.
