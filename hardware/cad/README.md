# CAD source

`HD1910_light.blend` is the source CAD of the arm, made in Blender (5.2). Every part of the arm and the gripper is in it, in millimetres, with the arm upright (every joint at zero).

| Collection | What it holds |
|---|---|
| `Base_fissa` | Base of the MuJoCo model: the one-piece pedestal `base_unica_refined` (also in `Base_unica_Waveshare_board`) and the J1 servo |
| `Base_piatta` | Flat base plate (`J1_base`, printed as `print/Base.stl`); not exported to MuJoCo |
| `Giunto_J1` | Shoulder: J2 servo and cable hole |
| `Giunto_J2` | Shoulder bracket (`J2_base`), upper arm link and J3 servo |
| `Giunto_J3` | Forearm link, plate under the J4 servo, J4 servo and flange |
| `frame` | Gripper main frame |
| `Gripper parallela` | Pinion (`Main gear`) |
| `rail Left`, `rail Right` | Slides, racks and fingers of the two jaws |
| `fori_pesi_light` | Lightening holes and cross-bars of the links |
| `HD1910`, `HD1910_scarichi` | The HD1910 servo model and the cut-outs for its horns |
| `Viteria` | M2 screws and washer |
| `Collisioni` | Collision shapes for the MuJoCo model (`*_collision` objects) |
| `Base_unica_Waveshare_board` | One-piece base for the Waveshare Bus Servo Adapter (A), with the dovetail for the calibration dock (`base_unica_refined`; `base_unica_rough` is the earlier draft, `maschera per stampa test dovetail` a test cut for printing the dovetail) |
| `Dock_station_removeable` | Quick-release calibration dock (`DOCK`), see [`docs/calibration_dock.md`](../../docs/calibration_dock.md) |
| `Base_unica_URT2_board` | One-piece base for the Feetech URT-2 (work in progress), with a copy of the board in place |
| `Waveshare Bus Servo Adapter (A)`, `URT-2 (scheda bus servo)` | Simplified models of the two servo bus boards (board outline, holes, connectors), from the makers' dimension drawings |

Objects named "da scalare in stampa" or "scalato" are boolean cutters; they are not printed.

The empties `rot_J1` to `rot_J4`, `slitta_dx` and `slitta_sx` are the joint frames. The MuJoCo bodies are placed on them.

## Exporting

- **MuJoCo model:** open this file in Blender and run [`software/simulation/mujoco/esporta_da_blender.py`](../../software/simulation/mujoco/esporta_da_blender.py) from the Scripting tab. It writes `modello_light.json` and the meshes next to the script and doesn't change the `.blend` file. See the [MuJoCo README](../../software/simulation/mujoco/README.md#updating-the-model-from-the-cad).
- **Printable parts:** the STL and 3MF files in [`hardware/print`](../print) are exported from this file and oriented for printing.

Blender has no STEP export, so there is no STEP file yet.

## Centre bracket

[`centre_bracket.py`](centre_bracket.py) is the bracket that holds the arm upright while the servos are centred (`hardware/print/Centre_bracket.stl`). It is a [build123d](https://github.com/gumyr/build123d) script, not part of the Blender file: run it with `cad run hardware/cad/centre_bracket.py` ([text-to-cad](https://github.com/earthtojake/text-to-cad)) and export `centre_bracket_print`, the part lying on its back as it prints. Its sizes come from the upper arm and the forearm (both 16 mm wide and 4.8 mm thick between their round ends) and the arrow on the pedestal, in the CAD frame.
