# pupperarm / arm2 — UNO Q arm (v10)

![Pupper Arm 6](hardware/arm/pictures/pupper_arm_6.png)


https://github.com/user-attachments/assets/3b6cd3ad-54d0-4a7c-867d-d6a07d7e3dab


Firmware and hardware for **Pupper Arm 6** (the v10, UNO Q version of pupperarm): a six-joint arm with a dragon-head gripper for the Mini Pupper, built from two MD-300-150 modules.

## Hardware files

The printable parts (STL), the STEP files of every part and of the assembled arm, the CAD scripts and the UNO Q body are in [`hardware/`](hardware/README.md). The arm's parts are in `hardware/arm/`; the dog body and motor models are kept apart in `hardware/unoq_body/`.

## What it is

A Mini Pupper with PUPPER ARM 6 on its back. Two ESP32-S3 boards talk over **ESP-NOW**: the dog decides every move, and the arm board follows.

```
pupperarm/
  pupper/   firmware for the dog (Mini Pupper ESP32-S3 board): gait, web page, hotspot, ESP-NOW master
  arm/      firmware for the arm board (MP4 ESP32 CORE): 6 motors on any two of CN3..CN6, ESP-NOW follower
  common/   shared: arm6_kin (the arm's kinematics + IK, a C port of arm6_kin.py) and arm_link.h (the protocol)
  tools/    tests that run on a PC (gcc): IK against arm6_kin.py, every dance pose, the pick reach
  teach/    recorded moves
  hardware/ the arm's STEP, STL and CAD scripts (hardware/arm) and the UNO Q body models (hardware/unoq_body)
```

## Build and flash

You need ESP-IDF 6.0 or newer. Open the ESP-IDF terminal and run these commands.

```
cd C:\esp6\projects\pupperarm\arm2\arm
idf.py set-target esp32s3
idf.py -p COM5 flash monitor        (use the arm board's port)

cd C:\esp6\projects\pupperarm\arm2\pupper
idf.py set-target esp32s3
idf.py -p COM4 flash monitor        (use the dog's port)
```

You only need `set-target` the first time. The dog keeps the leg calibration you saved with minipupperesp: the offsets, `fullrng`, `guard` and `height` in NVS "parameter". Flashing does not erase NVS, so you do not have to calibrate the legs again.

## Using it

1. Turn on both boards. The dog makes a hotspot called **pupperarm-XXXX** with the password **pupperarm**. The arm searches the Wi-Fi channels until it hears the dog, then pairs with it. Its screen shows `paired`.
2. Join the hotspot on your phone and open **http://192.168.4.1**.
3. The page has these tabs:
   - **Drive**: a joystick (touch it and the dog walks), height, body pose, and arm show-off animations. The animations also run while the dog is walking.
   - **Arm**: Enable / Limp / Hold, named poses, and live side and top views of the arm. Tap the top view (or drag on the side view) to move the fingers there with **inverse kinematics**. There are also IK sliders (x, y, z, finger angle, grip) and six joint sliders.
   - **Pick**: tap the object on the map and set its height, then press Go get it. The dog turns, walks up to the object, turns right so that the object is beside its left front foot, crouches, reaches, grabs and lifts. With **Assist** on, it stops above the object so you can nudge it and then press Grab. Put down sets the object down again.
   - **Dance**: 5 dances where the dog and the arm move together. In *Chicken head*, the fingers stay still in the air while the body moves.
   - **Studio**: test angles and offsets for the 12 leg servos (save and reload). For the 6 arm motors: jog, wiggle, map, flip and zeros, plus currents and speed.
   - **Link**: the ESP-NOW round-trip time (dog → arm → dog), lost packets and signal strength.
4. The red **STOP** button always works. It stops the dog and freezes the arm where it is. Press Enable on the Arm tab to continue.

## One-button shows

At the top of the **Drive** tab:

1. Put a small, light thing (2–5 cm wide) straight in front of the dog.
2. Set how far it is from the dog's face, and how tall it is.
3. Tap a show.

Every show says hello, walks up, picks the object up and **keeps it in the hand to the very end**: the fingers keep squeezing. Then it goes back to where it started and finishes with its own ending. **Put down** lets go, and **Stop** (or STOP) ends a show at any point.

| Show | Walking up | With it in the hand | Back to the start | Ending |
|---|---|---|---|---|
| Classic | big lazy wave | holds it up, proud sway | walks backwards, gentle sway | slow bow |
| Waiter | calm, folded, breathing | high like a tray, body sways | turns round, walks, turns back | holds it out and leans in |
| Explorer | periscope, looking around | turns it in the hand to inspect it | walks backwards | one wide sweep to show everyone |
| Party | on the beat: bounce, sway, finger snaps | dances with it, body bounces | walks backwards, still dancing | victory spin, held high |
| Delivery | big lazy wave | small sway, body sways | turns round, walks, turns back | two nods |
| **Cartoon** (fast Disney; the object goes on its **LEFT** side, *Object* = cm from its side) | a quick squash and POP hello; a double-take that SNAPS round to the thing on its left; then it crab-scurries sideways with its jaws chattering | a wind-up (rears up to the left, jaws wide open), a swoop and a grab on its left side, then squash and TA-DA | none: it swings the object out to the left, round behind it, and lets go ~4 cm above the floor | dusts its hands off, folds away, does a happy bounce |
| **Front to back** (every joint) | turn, shoulder, elbow, wrist roll, jaw pitch and grip all flow at once, none in step | twirls it round in the jaws with every joint, while the body moves on all six axes (forward/back, sideways, up/down, roll, pitch, turn) | swings it out to the left and round behind while crouching, then puts it down gently about 2 cm above the floor behind it, on its left | folds away, a bow with a wrist twirl |

**What makes them smooth:**
- Walks and turns ramp their speed up and down, and brake so they stop where they should.
- The arm is streamed: a new point every 30 ms along one continuous curve.
- Each arm motion fades in and out, so it always starts and ends on a still pose. The moves between them are single smooth moves.

The Cartoon show uses Disney's animation principles:

- **Anticipation:** a dip before every big move.
- **Squash and stretch:** the body drops, then pops up.
- **Overshoot and spring:** a move goes a little past its pose, then settles with a wobble.
- **Follow-through:** the wrist trails the swing.
- **Slow in and slow out.**

Every ease starts and ends at rest, and every arm point stays under the arm's own speed limit (300°/s) and acceleration limit (6000°/s²), so the arm follows the curve exactly.

`tools/test_show.c` checks every point of every arm motion, and every move a show makes between its poses (Put down included), against the limits, the dog's body and the floor.

## Router (Mangdang Wi-Fi)

Like minipupperesp, the dog also joins the router **Mangdang** (password `mangdang`). It reads the same saved settings (NVS `wifi_sta`), so a router you saved in minipupperesp is used here too.

- Once the dog joins, the screen shows its router address, for example `192.168.1.57  arm 2.3 ms`. Open that address from any device on the router.
- The hotspot **192.168.4.1** always stays on as well.
- To change the router, use the Link tab → Wi-Fi router. An empty name means hotspot only.

**How it works with ESP-NOW:** the radio can only use one channel at a time. With a router, the hotspot and ESP-NOW move to the router's channel, and the arm searches all channels and follows by itself.

**Limits:**
- While the dog is connecting to the router, the arm link drops for a second or two.
- If the router is not there, the dog tries 5 times and then gives up until the next restart, so the arm link stays steady.
- For the lowest, steadiest delay (dances, picking), hotspot only is best.

## Testing the arm alone (no dog)

Flash only `arm\`. If it hears no dog within 8 seconds of power-on, the arm board makes its own hotspot, **pupperarm-arm-XXXX** (password **pupperarm**). Join it and open **http://192.168.4.1**. The screen shows the name.

In arm-only mode it also joins the router **Mangdang**, like the dog does. The monitor prints `SOLO: router "Mangdang": arm page at http://192.168.x.x`, and the screen and the page header show that address too.

- **Move tab:**
  - Enable, Limp, Hold and STOP
  - the named poses
  - demo moves: Wave, Look around, Nod + snap, Grab in front
  - two smooth demos the arm board plays itself, streamed at 50 Hz like the dog does (`common/arm_demos.c`):
    - **Dragon bite** (10 s): it stalks, rears up roaring with its jaws wide, lunges and SNAPS, then shakes its catch like a puppy with a sock. Then it spits it out, tilts its head ("huh?"), grins and chatters its teeth.
    - **Noodle dance** (19 s): every joint flows at once with no stops, the head trailing the elbow like a wave. It has a lazy yawn, a "huh?" tilt and a jaw shimmy.

    Anything else you send (a pose, IK, Stop demo, STOP) stops them.
  - **Right → left**: it picks a thing up off the floor at its **front right** (in front of the right front leg), going as low as the arm reaches there. It carries it over to its left. Then, with **as high as it goes** (the default), it lifts it to the highest point on its left. That's the jaws about 21 cm above the floor, pointing 20° down, 9.5 cm out to the side so the thing falls clear of the legs. It **holds still** for a moment so it is steady, then opens: the thing drops. **set it down** puts it down on its left instead. First set **standing on** (**the dog** or **a table**). **Dog height** (default 70) tells it where the floor is. Grip: **750 mA** by default, the same as the dog's pick, aiming **14° tighter** than where the jaws stopped. The page shows the spots as rings in the top view, each step, how high it grasps, and how far apart the jaws stopped.
  - **Teach by hand**: hold the arm and press **Record**. It goes limp and records every joint and the jaws 50 times a second while you move it, for up to 60 s. **Stop recording** makes it hold where you left it. **Play smooth** plays it back with the hand shake filtered out (smoothing none / light / medium / strong, which is a zero-lag filter of 0.1 / 0.2 / 0.4 s) and the still bits at the start and end cut. It plays at any **Speed** (0.25 to 2×), but never faster than 250°/s per joint: faster parts are slowed down. Poses a hair past a limit are put onto the limit. When it **bites** (the jaws close from wide open, 50° or more, to under 44°), it holds something: until the jaws open again it aims 14° tighter and squeezes with the **Grip** strength, the same as the pick (**Squeeze** can turn that off). A mouth that just shuts is not squeezed. You showed it the poses, so the floor model isn't checked; the joint limits and the dog's keep-out are. **Download** saves the recording as a CSV file (`t_ms,yaw,sh,flex,roll,pitch,grip`, 20 ms apart). **Upload** loads one back, for example a smoothed one:
    ```
    python3 tools/smooth_teach.py pupperarm_teach.csv 250 1.0     (smoothing ms, speed) -> pupperarm_teach_smooth.csv
    gcc -O2 -o check_teach tools/check_teach.c common/arm6_kin.c -lm && ./check_teach pupperarm_teach_smooth.csv
    ```
    A recording can also say when it is holding something: an optional 8th column `squeeze` (1 = holding: squeeze; 0 = not). Without it, a bite is when the jaws close from wide open.
  - **Grip strength** (a slider in the Demo moves card, and the same value under Right → left and Teach by hand): how hard it squeezes what it bites, from 200 mA (gentle, for soft or light things) through 750 (normal) to 1200 (strong). It changes at once, even while it holds something. It always aims 14° tighter than where the jaws stopped, so the motors push at that strength.
  - **Chomp & toss** (a button under Demo moves, 14 s): your hand-taught move of 21 Dec, goofy, **slow and smooth** so the standing dog doesn't wobble. Its fastest joint is about 135°/s and its accelerations are about a quarter of the fast version's. It uses the same pick point on the floor at the front right, and lets go up high at its front left (half the turn of your recording, so it falls clear of the legs). It squashes and pops, sniffs, does a double take, then opens its mouth wide with a hungry tremble. It pounces and CHOMPS, squeezing at the grip strength while it holds, and shakes the object like a puppy with a sock. It lifts it with two proud bobs, swings it up and far over to its left (as in your recording), then comes back to the release spot. It looks left, gives the object one wiggle, and lets go properly: both jaws open wide (the upper jaw with the horns lifts about 34°, the lower drops about 18°) and stay open a moment. Then it goes straight back to its normal position in one smooth move, closing its mouth on the way. You showed it these poses, so the floor model isn't checked for it; the limits and the dog's keep-out are. `tools/make_chomp_toss.py` makes it: the keys, then slowed down (the 0.9) and smoothed with a zero-lag Gaussian (0.1 s), written as a table of samples every 20 ms. Run `python3 tools/make_chomp_toss.py teach/chomp_toss.csv 0.9 common/chomp_keys.h` (a lower number is slower). The same move is in `teach/chomp_toss.csv` to upload, and `teach/chomp_toss_preview.mp4` shows it.
  - **Chomp & toss (mirrored)** (the button next to it, 14 s): the same move on the other side. Put the thing on the floor at its **front left**; it bites it there and lets go up high on its **right**, then goes straight home. Each key's head is mirrored across the body (the head sits 23 mm right of the turn axis, so the turn angles are not simply flipped). Two things can't mirror: the post on the right stops the turn early, so the far swing goes only about 12 cm out to the right (the left one goes much further), and the head tilts lean the same way as in the original because wrist roll +90 is the end of its travel. The rest pose at the start and end is the same. Made with `python3 tools/make_chomp_toss.py --mirror teach/chomp_toss_mirror.csv 0.9 common/chomp_keys_mirror.h`; `teach/chomp_toss_mirror.csv` and `teach/chomp_toss_mirror_preview.mp4` are its CSV and preview.
  - **Throw** (its own card, under Right → left): put a light box (2–5 cm wide) on the blue ring on its right, on the floor or on something raised (set *Box sits at*: up to 6.5 cm on the dog, 2.5 cm on a table) and its height. It goes down, bites it (squeezing at the grip strength, 14° tighter than where the jaws stopped), lifts it, carries it over, turns straight out to its **left** (the camera) and winds up smoothly: arm straight up, head cocked back, a still moment. Then the throw, overarm, as hard as the arm goes: shoulder, elbow and head each make one short minimum-jerk stroke timed so all three are at top speed at the same instant (600 / 600 / 700°/s), and the jaws open just then. The upper jaw (behind the box) stops pushing, and the lower one (in front) keeps going at its top speed to get out of the way. For that fraction of a second the arm runs in a fast mode (`PA_P_FAST` in `common/arm_link.h`, `ctrl.c`): 600°/s for the arm motors and 800°/s for the jaws whatever the speed setting, 18000°/s² (3× the usual push), every motor at least 1200 mA. The poses are blended over 20 ms, not 40, so the stroke keeps its speed. In theory the box leaves at about 2.2 m/s, about level, from ~29 cm above the dog's floor, and lands ~0.5 m out. *Let go* moves the moment the jaws open, ±40 ms: earlier means it goes up more, later means flatter or down. Its timing matters (±20 ms changes a lot): try it a few times. Then it folds away. The dog will rock when it throws. `tools/test_throw.c` checks every raise, box height and holding opening, the paths between the steps, and the stroke's speeds.
  - IK sliders, and tapping the side or top view
  - joint sliders
- **Setup tab:** a step-by-step calibration: which motor is which, hold the pose, check the directions, try it.
- **Advanced tab:** everything from the dog page's Studio → Arm motors, including **To middle 155** and **Swap base / wrist connector**.

Choose what the arm is standing on:

- **a table** (the default): nothing goes below the base plate.
- **the dog**: the floor is the dog's floor.

The hotspot stays on channel 6, so a dog turned on later still pairs with the arm. While no phone is on the arm's hotspot, it also checks the other channels now and then, so it finds a dog that is on its router's channel. Use one page at a time.

## The arm must face the dog's front

The firmware's front is the screen end of the dog. With the arm on the dog, **Carry** must hold the gripper up in front of the face. If it reaches behind the tail instead, the arm is mounted turned round.

To fix it, take the screws out between the arm and its **yellow cross**, turn the arm half a turn (180°), and screw it back. The calibration stays valid, because the turn motor itself didn't move. Then point the arm straight along the body and tap **Zero here** twice on **J1 yaw** for the fine alignment. You can't fix this in software: the turn motor has about 150° of travel each way from its middle, so it can never reach the other end of the dog.

## Wiring the arm board

Plug the two motor modules into **any two of CN3, CN4, CN5 and CN6**. At power-on the arm board checks all four and uses the two that answer. Your wiring is the default: **base (bottom) module on CN6** (motors 1 2 3) and **wrist / gripper module on CN3** (motors 4 5 6). With other connectors, the lower-numbered one is the base. If base and wrist come out the wrong way round, tap **Swap base / wrist connector** (Advanced tab) once. It is remembered, and the calibration stays valid. The monitor prints which connectors it found, and the page shows them too.

The SPI pins are MOSI 6, MISO 17 and CLK 16, with chip selects CN3 = 15, CN4 = 7, CN5 = 4 and CN6 = 5. Which motor drives which joint is set in the calibration, so you do not need to rewire.

## Calibrating the arm (once)

Do this in Studio → Arm motors.

1. Make the arm limp. **Wiggle** each motor from 1 to 6 and write down which joint moves. Type the six motor numbers for J1 yaw, J2 shoulder, J3 elbow, J4 roll, J5 finger A and J6 finger B (for example `123456`), then press **Set map**.
2. Hold the arm by hand in the **reference pose**:
   - pointing straight forward
   - upper arm vertical
   - forearm level
   - wrist rolled so the finger pivot axis is horizontal
   - both fingers straight forward and closed
3. Press **Set ALL zeros** twice. The calibration is saved on the arm board.
4. Press Enable, then jog each joint by +5. If a joint turns the wrong way, press **Flip** for it (its zero is kept). To redo one joint later, put it at its reference angle and press **Zero here**.

The arm will not follow poses until it is calibrated.

## How the link works

- The dog's hotspot is fixed on channel 6, and ESP-NOW shares that channel. Power saving is off on both boards, so the delay stays low.
- The dog broadcasts HELLO. The arm answers with HELLO_ACK and the two boards add each other as peers.
- The dog sends these packets:
  - POSE: 6 angles, a move time and flags (streaming or a planned move)
  - CMD: enable, limp, stop, calibration and other commands
  - PING every 0.5 s
- The arm sends these packets:
  - STATE every 40 ms: measured pose, motor angles, current, temperature, faults and packet counters
  - PONG, right away, in answer to each PING
  - CAL whenever the calibration changes
- If the arm hears nothing for 1.5 s, it holds still where it is and starts searching for the dog again.
- The arm checks every target itself against the joint limits, and it stops on these faults: a silent board, a motor above 65 °C, or a joint stuck more than 15° away from its target.
- The dog also checks every pose against the floor and against a box around its own body, head and legs.

The packet layouts are in `common/arm_link.h`. Every packet starts with a magic number, a version, a group ID and a sequence number, so two pupperarms near each other will not mix their packets up (change `PA_GROUP` for a second pair).

## Limits worth knowing

- **Picking needs no sensor.** It goes by where you tap and by odometry, which is the walking the dog commanded multiplied by the scales on the Pick tab. On a new floor, test with Assist first and adjust walk scale and turn scale.
- **Where it can reach the floor** (crouched to 50 mm), shown in green on the map:
  - v10: a band on its **left**, x about −50…60 mm and y 95…125 mm (it picks at 10, 115, beside its left front foot)
  - a small patch at the front right
  - not in front of the face any more (the arm is shorter)

  The dog walks up, then turns so that the object ends up at the spot on its left.
- **Holding:** once the hand closes, it **never lets go by itself**, only on **Put down** (or Cancel). It keeps squeezing with the **Grip** strength from the shows card (default 750 mA, 200–1200, saved), aiming 14° tighter than where the fingers stopped on the object, so the fingers push at the full strength. Changing Grip while it is holding takes effect at once. If the arm reports a motor too hot, lower Grip. If the fingers end up less than 10° apart (it may have missed), the eyes look nervous, but the hand stays shut anyway.
- **Not tested on the real hardware:** none of this has run on the real robot yet. The geometry comes from the CAD and the tests in `tools/`. The first time, keep the arm limp, calibrate it, and try slow named poses (Carry, Fold away) before IK and dances. Keep a finger on STOP.

## Tests (on a PC)

```
cd tools
gcc -O2 -o test_kin test_kin.c ../common/arm6_kin.c -lm && ./test_kin < cases.txt
gcc -O2 -I../common -I../pupper/main -o test_moves test_moves.c ../pupper/main/moves.c ../pupper/main/body.c ../common/arm6_kin.c -lm && ./test_moves
gcc -O2 -I../common -o test_pick test_pick.c ../pupper/main/moves.c ../common/arm6_kin.c -lm && ./test_pick
gcc -O2 -o test_solo test_solo.c ../common/arm6_kin.c ../common/arm_demos.c -lm && ./test_solo
gcc -O2 -I../common -I../pupper/main -o test_show test_show.c ../pupper/main/moves.c ../pupper/main/body.c ../common/arm6_kin.c -lm && ./test_show
```

The tests check:

- **test_kin:** the C kinematics against `arm_kin_v10_ref.py`: 4000 fk / IK poses and 1181 `yaw_min` points (largest difference 0.0001). `python3 gen_cases.py` makes `cases.txt` again.
- **test_moves:** every dance and animation pose against the limits, the floor and the dog's body, and (v10) every move between them.
- **test_pick:** the pick poses at every object height at the left-side spot, and (v10) every move of the pick and the put-down.
- **test_solo:** the arm-only demo poses on a table and on the dog, and (v10) every move between them. Also the two smooth demos (Dragon bite, Noodle dance), every 10 ms, plus how fast and how hard the joints move.
- **test_show:** every point of every show flow and cartoon gag (speeds and pushes included), every move between the poses each show goes through, the pick spot (x ±20 mm, y ±10 mm), and holding wide things.
