# Robot turn simulation, 2026-11-04

Purpose: check the left/right turn candidate before flashing (user request: "check and simulate if this can work before i bootsel it").

## Method

`robot-turn-sim-2026-11-04/sim.c` compiles the real `line_follow.c` from the build under test on the Mac (kernel header stubbed, `tkernel.h`) and drives it with a simulated robot on a drawn track. The line task code (normalise, offset shaping, LINE_LOST, LINE_FOUND and JUNCTION timing, publish) is the real code. Motion steering (`follow_targets`) and the vehicle reactions (slow start, junction, sweep, safe stop) are re-implemented from `motion.c` and `vehicle.c`.

Assumed, not measured: 18 mm line, 5 mm sensor spot, white 250 and black 3600 raw with plus or minus 40 noise, 120 mm track, wheel speed lag 80 ms and top speed 220 mm/s (robustness run: 150 ms and 180 mm/s). The centre sensor's distance ahead of the axle (D = 40, 60, 80 mm) and the left sensor's spacing (S = 15, 25, 35 mm) are unknown, so every result covers all nine combinations, with 3 noise seeds each. Track: 500 mm straight, a 180 degree arc of radius 60 to 500 mm, then a straight. Junction tests use a straight with a perpendicular right, left or cross branch, or a 45 degree right fork to drive past.

Not modelled: wheel PID and motor dead band, wheel slip, sensor lag, battery, IMU, obstacles, barcodes.

## Validation against the real robot

The 14:30 build (B: side memory, KP 100 KD 60, junction drives straight, sweep starts left) reproduces the user's floor report: both directions fine on normal curves, right turns lost from about 150 mm radius and tighter (safe stop), left turns fine down to 80 mm.

## Results

| Build | Right 180 degree turns | Left | Junctions |
|---|---|---|---|
| B, 14:30 (run on the floor) | clean to 200 mm, safe stop from 150 mm | clean to 80 mm | perpendicular all pass |
| C, 14:38 (flashed, not run) | clean to 200 mm, safe stop at 150 mm in all 9 geometries | same as B | perpendicular all pass |
| F, final candidate | clean to 100 mm (one geometry sweeps at 100), recovers by sweep at 80 mm | clean to 80 mm | perpendicular all pass; 45 degree right fork pulled in at D 60 to 80 |
| F, slow motors | clean to 120 mm in all geometries | clean to 100 mm | all pass |

Failure found in C (trace at 150 mm, D 60, S 25): offset saturates at +500 on full black, which steers about 50 mm/s of difference, just short of the 104 mm/s a 150 mm radius needs at 130 mm/s, so the centre drifts across the line. The crossing logic turns right, but on the way back the sensor grazes the line's far edge without reaching black, falls back to white, and is reclassified as line to the left, so the robot turns left away from the line.

F changes in `line_follow.c`: the crossed state stays until the centre reaches black (grey readings no longer flip it), and a centre held on full black ramps the offset up by 30 per 10 ms (`BLACK_RAMP`, 15 and 60 also tried; 30 best). Turns of 60 mm radius fail on every build (tighter than the robot can follow at this speed).

## Limits

Simulation results are evidence, not proof. Absolute radii depend on the assumed motor model. The 45 degree fork result matters only if the track has a shallow right fork the robot must drive past without a barcode.

## Loop fork (added after the user's video, IMG_7132.MOV)

Course seen in the video: rounded-rectangle outer loop, straight-through cross junctions with barcodes beside the line, and a racket-shaped loop whose stem splits into left and right arms with rounded corners. The user's "right turn on a junction" is taken to be that fork (inference from the video plus "about to start a right loop").

Simulated as the main track turning right with a left arm of the same radius leaving the fork point (`./sim F`, branch type 5). No barcode latched, as in the floor runs (every summary shows 0 barcodes read).

| Fork radius | Build B (14:30, run) | Build F (flashed 15:15) |
|---|---|---|
| 200 mm | safe stop or sweep in 6 of 9 geometries | right arm cleanly, all 9 |
| 150 mm | safe stop, all 9 | right arm cleanly, all 9 |
| 120 mm | mostly safe stop | right arm cleanly, all 9 |
| 100 mm | mostly safe stop | clean in 6, by sweep in 3 |

B trace (150 mm, D 60, S 25): JUNCTION fires at the fork, the no-barcode STRAIGHT action drives 100 mm into the loop's white interior, the line is lost, and the left-first sweep fails. This matches the user's report of going left at the loop. F ignores the junction because no barcode is latched and follows the right edge into the right arm.

Not covered: completing the loop and passing the fork again from the left arm, and a latched barcode turn at the fork (that runs JUNCTION_ADVANCE then a 90 degree turn, which depends on turn calibration).
