# INF2004 robot car - handoff (2026-11-04)

Replaces the 2026-11-03 handoff. Repo: github.com/ayumisit/INF2004-EMBEDDED-SYSTEMS,
branch `fix/robot-movement-barcode-mqtt`, base commit `7aa34de`. **Nothing is
committed.** Each buddy commits their own part (see "Split").

## What's in this zip

| Path | What |
|---|---|
| `INF2004_robot_handoff_2026-11-04/` (top level) | The full project tree as it runs on the robot today. Use it to replace your old copy completely. Wi-Fi credentials removed. |
| `handover/HANDOFF.md` | This file. |
| `handover/firmware/mtk3pico_smp0_usb_cdc_wifi_dhcp_mqtt.uf2` | The exact UF2 flashed and run on 2026-11-04 15:15 (see "Firmware" for its limits). |
| `handover/working_changes.patch` | Every change against `7aa34de` (32 files). `git apply` on a clean `7aa34de`. |
| `handover/changes_since_2026-11-03.patch` | Only today's changes (3 files) on top of the 2026-11-03 handoff. |
| `handover/simulation/` | Host simulation of the turn logic: `README.md` (method and results), `sim.c`, result tables. |

Delete `handover/` before copying the tree into a git clone.

## Setup, build, flash, monitor

Same as before:

1. `cp config/wifi_credentials.example.h config/wifi_credentials.h`, fill in SSID,
   password and `MQTT_BROKER_IP` (the broker PC's IP; baked into the firmware).
   Never commit it. iPhone hotspot: Maximise Compatibility on, keep the hotspot
   screen open while the robot joins, or it drops off Wi-Fi.
2. Build (Arm GNU toolchain, Pico SDK, GNU make 4.x):

       cd build_make
       gmake SMP=0 CONSOLE=usb_cdc WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1 WIFI_DHCP=1 \
             MQTT=1 DEBUG_MON=1 BENCH_NO_IMU=1 PICO_SDK_PATH=<pico-sdk> -j8

   Do a clean build (delete the old `build_make/mtkernel_3` object files) when
   you switch compiler or copy a tree that already holds objects.
3. Flash: hold BOOTSEL, plug in USB, copy the `.uf2` onto `RPI-RP2`.
4. Monitor: `mosquitto -c tools/mosquitto_robot.conf -v` and
   `python3 tools/tlm_decode.py monitor --broker <pc ip>`. Live tunes
   (`tune steer_kp 130`, etc.) reset on power cycle.

Checks on this tree: host tests 98 checks, 0 failures; decoder 23/23; Barr-C clean;
firmware builds with no warnings.

## Firmware

The UF2 in `handover/firmware/` is the one that ran on the robot. Two caveats:

- It contains the Wi-Fi SSID and password of the hotspot used for testing,
  and broker IP 172.20.10.2. It will only connect on that hotspot with the
  Mac at that address. Do not share it outside the team; rebuild with your own
  `wifi_credentials.h`.
- It is not byte-identical to a clean build of this tree. That build reused
  kernel, lwIP and unchanged module objects compiled on 2026-11-02 with GCC
  15.3, while today's files were compiled with GCC 13.3. Every object that
  reads `robot_cfg.h` was rebuilt today, so all of today's settings are in it.
  A clean GCC 13.3 build of this tree gives a slightly larger UF2 from the same
  source; that clean binary has not been run on the robot.

## Changes since 2026-11-03

All verified items are from floor runs with telemetry over MQTT unless noted.

1. **Encoder pins (robot_cfg.h).** The old pins (left A GP26, right A GP6) are
   both channels of the robot's LEFT wheel: the two counts moved in lockstep
   through steering, so the right wheel had no speed feedback. Now left GP6/GP26,
   right GP16/GP17. Verified wheels up: left wheel alone 1298 edges with right 0,
   right wheel alone 1231 with left unchanged. The 2026-11-02 "1693 edges / 300 mm"
   and the live-tuned Kp 65 / Kd 110 were measured with the wrong pins.
2. **Steering gains (robot_cfg.h).** `STEER_KP_MILLI` 100, `STEER_KD_MILLI` 60
   (the last values that drove well with correct pins).
3. **Off-edge steering (line_follow.c, `shape_offset`).** The robot follows the
   line's right edge. When the centre goes white, the offset now ramps towards
   the side the line went instead of jumping: left normally; right if the
   centre saw black within 150 ms (it crossed the whole line on a right curve),
   held until the centre reaches black again. On full black it ramps further
   right (`BLACK_RAMP` 30 per 10 ms). This removes the steering kicks from the
   left sensor flickering and the "turns left at the start of a right curve" fault.
4. **Line loss time (robot_cfg.h).** `LINE_LOST_MS` 150 to 500, so the ramped
   turn can find the line before a sweep starts.
5. **Junctions (vehicle.c).** A junction while following runs an action only if
   a barcode is latched. Without one it keeps following. Reason: every turn on
   the course has a barcode, and tight curves and the loop fork were raising
   false junctions whose default "straight 100 mm" drove the robot off the line.
6. **Sweep direction (vehicle.c).** The line-reacquire sweep starts on the side
   the line was last seen instead of always left.

Floor results:
- Encoder fix plus 3 to 4: normal left and right curves fine.
- Loop fork (racket loop, 2026-11-04 15:38, final build): strayed at the start
  of the curve, then got back onto the line by itself. Not logged (the robot
  dropped off Wi-Fi), so it is unknown whether that was the crossing recovery
  or a sweep. If it is the crossing, try `tune steer_kp 130` live.

Simulation (`handover/simulation/README.md`): reproduces the floor result of
the previous build. For the final build it predicts right turns clean to about
100 mm radius (120 mm with slower motors), left unchanged, perpendicular
junctions pass, and the loop fork taken correctly to 120 mm. Known weak spot:
a 45 degree right fork that the robot should drive past can pull it in.

## Open items

- Barcode reader still not reading on the course (every run summary shows 0
  barcodes). With one working, a latched right at the loop fork would replace
  line following there with JUNCTION_ADVANCE plus a 90 degree turn; turn angles
  are still uncalibrated.
- Right-only junctions are not detected (needs left sensor and centre black).
- Junctions with no barcode are no longer counted in telemetry. Check the brief
  if every junction must be recorded.
- IMU: the chip at 0x1D is an LSM303D, not the LSM303DLHC the driver expects.
  A candidate LSM303D driver exists in the monorepo notes, not in this tree;
  this tree still needs `BENCH_NO_IMU=1`.
- Steering tuned only on a few curves; recheck on the full course.

## Split (file -> who commits it)

As in the 2026-11-03 handoff, plus today's three files:
- buddy2: `robot_cfg.h` encoder pin lines and steering gains.
- buddy3: `buddy3_line/line_follow.c`; `robot_cfg.h` `LINE_LOST_MS`.
- integration: `integration/vehicle.c` (junction rule, sweep direction).

Earlier list:
- buddy1: `app_program/buddy1_comms/*`, `tools/tlm_decode.py`, `docs/MQTT_SETUP.md`,
  `docs/MQTT_PROTOCOL.md`, `tools/mosquitto_robot.conf`,
  `config/wifi_credentials.example.h`, README broker-IP note.
- buddy2: `buddy2_motion/motion.c`, `buddy2_motion/encoder.c`, `platform/tune.c`.
- buddy3: `buddy3_line/*`, robot_cfg.h barcode/IR/speed lines, `tests/test_main.c`,
  README barcode wiring row.
- buddy5: `buddy5_obstacle/obstacle.c`.
- integration/shared: `integration/vehicle.c`, `integration/debug_mon.c`,
  `build_make/mtkernel_3/app_program/subdir.mk`, `docs/GETTING_STARTED.md`,
  `tools/barr_check.py`.

`robot_cfg.h` is touched by buddies 1, 2 and 3: stage it in parts with `git add -p`.
