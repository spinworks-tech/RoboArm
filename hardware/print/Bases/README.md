# Bases

One-piece bases: the plate the J1 servo sits on, with a box underneath for the servo bus board, all printed as a single part.

## Waveshare driver board compatible

For the Waveshare Bus Servo Adapter (A).

| File | Size (mm) | Notes |
|---|---|---|
| `Base with quickrelease docking for Waveshare board.stl` | 92 × 90 × 24.4 | Base with the box for the board, which hangs upside down under the top plate on four bosses (Ø2.2 mm holes, 37 × 28 mm pattern). The DC jack, the screw terminal and the USB-C come out through the window in the −y wall. The J1 servo's cables come up through the two holes under its connectors. A dovetail on the +y side takes the calibration dock |
| `Base with quickrelease docking for Waveshare board - M2 self-tapping holes.stl` | 92 × 90 × 24.4 | The same base, with the four board holes of the pedestal (`../Base_arrow.stl`): Ø1.75 mm, 5 mm deep, with a 0.3 mm Ø2.05 mm lead-in, so M2 self-tapping screws bite into the plastic. In the base above the holes are Ø2.2 mm, too loose for them. Everything else is identical |
| `Docking station quickrelease.stl` | 50.4 × 48.8 × 69.1 | Calibration dock (issue #20). It slides onto the base's dovetail and holds the arm by the J4 servo in a known pose, whatever tool is mounted, to set the zero of J1, J2 and J3. Pose, DH table and angles: [`docs/calibration_dock.md`](../../../docs/calibration_dock.md) |

**Bambu Studio project:** [`Base_Shoe_WAVESHARE.3mf`](Base_Shoe_WAVESHARE.3mf), for the Bambu Lab A1 (0.4 mm nozzle, 0.20 mm Standard, Bambu PLA Basic, 15 % infill, 2 walls, tree supports, auto brim). Plate 2 prints the M2 self-tapping base (top plate on the bed) and the dock (lying on its side) together; plate 1 is the dock alone, standing upright.

All three STLs are still in their place in the CAD (arm frame, top of the base plate at z = 6.45 mm), not turned for printing. The base prints upside down, top plate on the bed.

Source: collections `Base_unica_Waveshare_board` and `Dock_station_removeable` in [`hardware/cad/HD1910_light.blend`](../../cad/HD1910_light.blend). The M2 self-tapping variant isn't in the Blender file: it was made from the two STLs, taking the four board holes from the pedestal.

## URT-2 compatible (work in progress)

A version of the same base for the Feetech URT-2 board (collection `Base_unica_URT2_board` in the Blender file) is being designed. There is no STL yet.
