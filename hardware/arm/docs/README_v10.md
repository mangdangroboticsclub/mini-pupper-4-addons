# v10: slimmer arm with a dragon head on the one-piece UNO Q base

Complete set: print everything here. New against v9: the upper arm is 31.6 mm wide (was 35.6), its two cap screws and the four board posts moved, and the block between elbow and ring has a bevel.

Nothing here has been printed or tested. The checks are CAD and mesh checks.
Six joints, same servo mapping as now. The whole arm is reprinted, because both arm lengths changed.

## What changed

| | Your arm now | v8 |
|---|---|---|
| Upper arm (shoulder to elbow) | 75 mm | 66 mm |
| Forearm (elbow to jaw pivot) | 60 mm | 52 mm |
| Pivot to tip | 76 mm | 66 mm |
| Shoulder to tip, stretched | 211 mm | 184 mm |
| Upper arm width | 35.6 mm | 31.6 mm (the ESP32 board is 30 mm) |
| Ring round the gripper motor | 7.4 mm thick, 76 mm across | 4.8 mm thick, 71 mm across |
| Base | plate + seat + post + bridge on the cover | cover, base and post in one print, 3.5 mm lower |
| Fingers | two flat fingers | dragon head: upper jaw with teeth, hooked nose, nostrils, brow, eyes and two horns swept back over the ring; lower jaw with teeth |

The ring is still there, on one side only. It cannot go while the gripper motor's 9 cm cable comes out of its back pin and the arm keeps 6 joints.

## Print

Session 1, black, no supports: `plates/session_1_black.stl` (196 x 98 mm)
* `upper_inner_b`, `upper_cap_esp_b`, `forearm_yoke`, `rod_screw`

Session 2, yellow: `plates/session_2_yellow_small_parts.stl` (205 x 79 mm)
* `arm_bridge`, `wrist_cap`, `jaw_upper_horn`, `jaw_lower_ring`, `hub_badge`
* Support under the round hub of `jaw_lower_ring` only (build plate only), as on your current finger.

Session 3, yellow, alone: `stl/yellow/unoq_cover_base_with_post.stl`
* As it sits on the robot: skirt down, post up. Supports on, build plate only. 4 walls.

Both plates come in at the middle of the A1 bed when you import them. Printed total about 82 g.

## Hardware

Same as your arm now (M2 and M1.6 only), minus the old base screws:
* Base: 8x M2 x 4 from inside the cover into the horn, 2x M2 x 8 through the bridge into the post.
* Elbow: 2 bearings 6 x 10 (yours are 2.5 wide: push both to the bottom of the pocket), 2 heat inserts M2 x 3 x 3.2, as in v5.
* Jaws: the lower jaw goes on the motor ring (M1.6), the upper jaw with the horns on the round horn (8x M2 x 4). Horns up when roll is +90.
* The teeth of the two jaws mesh. They are 2.5 mm high and run across the full width, so they also grip.

## Reach and limits (CAD sweeps)

* Floor, left of the dog: grasp point x -61 to 79 mm, y 54 to 123 mm.
* Floor, right of the dog: x 25 to 77 mm, y -75 to -115 mm (a small patch, front-right).
* Floor in front of the dog: not reachable any more. The floor is 121 mm below the shoulder and the display is in the way; that needs the old lengths.
* Turning: to the left free up to +180. To the right: -65 with the arm low, -55 at 30 deg shoulder, -30 at 60 deg, -15 at 90 deg, -10 at 110 deg.
* Elbow 15 to 105 deg: no overlap in 43 pairs of parts. Jaws close at grip about 4 deg (teeth meshed). Jaw angles -70 to +140 with at least 1 mm from the horns and jaws to the ring, for roll -90 to +90.

## For the code

`arm_kin_v10.py` (checked against the CAD: 0.0000 mm over 200 random poses):
`AX = (8.0, 0.9)`, `Z0 = 42.3`, `L1, L2 = 66, 52`, `FINGER = 68`, `GRASP = 52`, `yaw_min(sh)`. Axes and servo mapping are unchanged.

## Not checked

* The turning and floor-reach sweeps were not repeated for the narrower arm; it can only have more room than before.
* Put the upper arm's two cap screws in before the ESP32 board: one of them sits under the board.

* The reach sweeps were run with the v8 jaws (2 mm shorter at the tip, no horns). The horns can touch the dog's body in folded poses with the head pitched far back.
* The horns are thin at their tips (about 1 mm). They may break if the head hits something.

* Anything on hardware. Fit of the cover on the UNO Q body (outline and corner holes are your file).
* My dog model is the earlier body; reach and display numbers are approximate for your robot.
* The thinner ring is more flexible than the old one. If the head sags or twists, tell me and I make it deeper.
* The post prints upright (layers across it). Do not lift the robot by the post or the arm.
* UNO Q header windows lie partly under the turning motor; tall plugs there will be hit.
