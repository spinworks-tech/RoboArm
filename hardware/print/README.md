# Printed parts

3D-printed parts for the RoboArm.

| File | Size (mm) | Notes |
|---|---|---|
| `Base.stl` | 90 × 90 × 6.5 | Base plate |
| `Part_A_long_bar.stl` | 126.5 × 24 × 6.5 | Arm link |
| `Part_B_block.stl` | 42 × 27 × 42 | |
| `Part_C_tall_post.stl` | 24 × 38 × 87.6 | Post on a 4.8 mm flange (two touching bodies in one file) |

Each STL is still placed where it was on the original print plate, so import them together to get that layout back.

## Printing

- `RoboArm_A1_TexturedPEI.3mf`: Bambu Studio project with all four parts on one plate, for the Bambu Lab A1 (0.4 mm nozzle) and the Textured PEI plate. About 2 h 40 min and 58 g of PLA.
- [`profiles/`](profiles/): Bambu Studio process and filament presets. Import them with File > Import > Import Configs (details in the [profiles README](profiles/README.md)).

Main settings: 0.20 mm layers, 3 walls, 15% rectilinear infill, tree supports at 30°, 5 mm outer brim.
