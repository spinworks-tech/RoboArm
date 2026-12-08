# Bambu Studio presets

Process and filament presets for the Bambu Lab A1 with a 0.4 mm nozzle. They were converted from the ELEGOO Slicer profile "0.20mm Standard Settings per robot spinworks 0.4 nozzle" (Elegoo Centauri Carbon 2 printer) and the Elegoo PLA+ filament.

| File | Preset name in Bambu Studio |
|---|---|
| `0.20mm_Standard_robot_spinworks_BBL_A1.json` | Process: "0.20mm Standard robot spinworks @BBL A1" |
| `Elegoo_PLA_BBL_A1.json` | Filament: "Elegoo PLA+ @BBL A1" |

## How to import them

1. In Bambu Studio, choose **File > Import > Import Configs**.
2. Select both `.json` files.
3. At the top, pick the printer "Bambu Lab A1 0.4 nozzle". The presets appear among your user presets.

## What they set

**Process**, based on "0.20mm Standard @BBL A1":

- 3 walls
- 3 top layers (the 1.0 mm minimum top thickness still gives 5 layers at 0.2 mm, as in the original)
- 3 bottom layers (0.6 mm)
- 15% rectilinear infill, 25% infill/wall overlap
- Supports on: tree (auto), 30° threshold, 0.2 mm Z distance, rectilinear base with 1 mm spacing
- 0.1 mm elephant-foot compensation

Speeds, accelerations, line widths and flow stay at Bambu's A1 values, because they depend on the printer.

**Filament**, based on "Generic PLA @BBL A1":

- Nozzle 220 °C
- Bed 55 °C (Textured and Smooth PEI), 45 °C on the Cool Plate
- Fan 50–100%, off for the first layer
- Max volumetric speed 20 mm³/s, density 1.30 g/cm³

Pressure advance isn't included: the A1 calibrates it automatically (dynamic flow calibration).
