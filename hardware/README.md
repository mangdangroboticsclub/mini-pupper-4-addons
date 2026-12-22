# Hardware: Pupper Arm 6

A six-joint arm with a dragon-head gripper for the Mini Pupper with the UNO Q body, built from two MD-300-150 modules.
All printed parts are PLA. Screws are M2 and M1.6 only. The firmware for it is in the folders next to this one.

![arm on the body](arm/pictures/arm_on_the_unoq_body.png)

## Folders

| Folder | What |
|---|---|
| `arm/step/parts/` | Every printed part as STEP, one file each, in its printing position. Open these to change a part. |
| `arm/step/pupper_arm_6_assembly.step` | The arm assembled: printed parts, two motor modules, horns, bearings, ESP32 stand-in. Frame: x forward, y left, z up, mm. |
| `arm/stl/` | The printed parts as STL, plus ready Bambu A1 plates in `arm/stl/plates/`. |
| `arm/cad_source/` | The CadQuery (Python) scripts that generate every part and both assemblies. |
| `arm/docs/` | Build notes (`README_v10.md`), part list, kinematics reference, the frame matrix. |
| `arm/pictures/` | Renders. |
| `unoq_body/` | The dog body with the UNO Q (`unoq.STEP`), its original top cover, the motor module, and the arm mounted on the body (zipped STEP). Kept apart because these are not arm parts. |

## Printed parts

| Part | Colour used | Print |
|---|---|---|
| `unoq_cover_base_with_post` | yellow | As it sits on the robot: skirt down, post up. Supports on, build plate only. 4 walls. |
| `arm_bridge` | yellow | Flat, bearing cup up, 100 % infill. |
| `upper_inner_b` | black | Ring face on the bed, 4 walls. |
| `upper_cap_esp_b` | black | Flat, the four board posts up. |
| `rod_screw` | black | Flat side on the bed, 100 % infill. |
| `forearm_yoke` | black | Flat side on the bed, no supports, 4 walls. |
| `wrist_cap` | yellow | Lap tongue on the bed, 100 % infill. |
| `jaw_lower_ring` | yellow | Arm flat on the bed, support under the round hub only. |
| `jaw_upper_horn` | yellow | Arm flat on the bed, horn pocket up, no supports. |
| `hub_badge` | yellow | Flat. Optional, glued into the cap recess. |

Printed total is about 82 g. Hardware and assembly are in `arm/docs/README_v10.md`.

## Changing the design

- **Quick way:** open a file from `arm/step/parts/` in any CAD program, change it, export STL.
- **Parametric way:** edit `arm/cad_source/arm7.py` (the arm) and run `python run.py export_step.py` inside `arm/cad_source/`.
  It needs Python with CadQuery 2 (2.8 was used), numpy and trimesh, and reads the three reference files in `unoq_body/`.
  The new STEP files appear in `arm/cad_source/out/step/`.
- `kin7.py` and `xr.py` were used for collision checks and pictures; `kin7.py` also needs the Mini Pupper simulator meshes and is not needed for the parts.

## The assembly pose

Both assemblies show: turn 0, shoulder 40, elbow 70, wrist roll 90, jaw pitch 20, jaw opening 30 (degrees).
`arm/docs/body_to_assembly_frame.json` holds the matrix from the arm's frame to the body file's frame.

## Things to know

- The arm's cover base (`unoq_cover_base_with_post`) replaces the dog's top cover. It is built on `unoq_body/unoq_top_cover.STEP` (long header slots). The top cover inside `unoq.STEP` is a newer one with single pin holes; the outline and the four screws are the same.
- Horns, bearings, screws and the ESP32 board are simple stand-in shapes.
- Checks were done in CAD: every part is one valid solid, and the arm has no overlap with the dog body in the assembly (0.15 mm3 of touching faces).
