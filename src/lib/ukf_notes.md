# UKF localization: how it works now, and how to tune it

Supersedes the speed-gate design described in `littleX_ukf_plan.md`.

## Where things live

| What | Where |
|---|---|
| Every hardware number (sensor positions, field size, wheel offsets, sensor latency, IMU lead) | `robotConfig()` and the `DISTANCE_SENSORS` table in `src/main.cpp` |
| Filter tuning knobs | `loc::Tuning` in `include/localization/robot_config.hpp` |
| The filter | `src/lib/localization/ukf.cpp` |
| Raw sensors to filter (gating, latency shift, recovery) | `src/lib/localization/localizer.cpp` |
| PROS task, writes into LemLib, SD log | `src/lib/localization/ukf_task.cpp` |
| Calibration run on the robot | `src/lib/ukf_calibration.cpp`, `ukfCalibration()` |
| Laptop simulator / log replay / fit | `tools/ukf_tool.cpp` (`make -C tools`) |

## Why autos were off by inches at speed

1. **The walls were switched off while moving.** The speed gate threw away every reading above
   10 in/s, so every move ran on odometry alone. The correction came after the robot stopped,
   which is after it had already grabbed or scored. The Python sim used the walls on every step
   with no latency, so it never showed this.
2. **Speed errors are bias, not random noise.** The tracking wheels skid or lift under hard
   acceleration and braking, the IMU and wheels are sampled at slightly different times (the
   horizontal wheel is 6.75 in off center, so a few ms of skew in a fast turn is about 0.5 in),
   and calibration was done slowly. A UKF only removes random, zero-mean error.
3. **The filter was too sure of itself.** After a fast move it could reject the very readings that
   would fix it, and its recovery needed 2 sensors disagreeing for 1 s, which never happens in an auto.
4. **The UKF and LemLib both wrote the full pose every loop**, so the pose the controllers saw
   ran up to one loop ahead while driving.

## What changed

- **Walls used while driving.** Each reading is checked against where the robot *was* when the
  reading was taken: `sensorLatencyMs` ago, from a 640 ms odometry history. A reading whose range
  is changing fast is trusted less (`latencySigmaMs`). Only very fast spins are skipped
  (`maxTurnRateDegPerS`). Set `useWhileMoving = false` to get the old speed gate back.
- **Each sample is used once**: when its value changes. A parked robot's reading is reused every
  `reuseMs`.
- **One-sided outlier gate.** Something in the way can only make a reading short. Short surprises
  are rejected at 3σ, long ones only at 6σ.
- **New lost recovery.** Each sensor keeps a running average of its NIS. The filter widens its
  uncertainty when 2 sensors disagree for 150 ms, or when 1 sensor keeps reading long (an object
  can't cause that).
- **Speed-aware odometry noise**: `wheelVarPerInchPerAccel` (hard acceleration) and `wheelVarPerRad`
  (turn scrub).
- **`maxIncidenceDeg` 35 → 20.** The beam is about a ±12° cone and reads ~9% short at 30°. Moving
  readings are often at diagonal headings.
- **IMU lined up with the wheels in time** (`imuLeadMs`). Rotation sensors and the IMU now run at
  a 5 ms data rate.
- **Corrections, not poses, go into LemLib.** LemLib's odometry stays the motion source. The UKF
  adds only what the walls changed. When parked, the whole UKF pose is written.
- **Optional wheel scale states** (`estimateWheelScale`, off). In the sim, slip and scale error
  look alike from the walls, so it didn't help. Measure scale with the calibration instead.
- The SD log now holds the config, so a log can be replayed on the laptop with the same numbers.

## Simulated results (`tools/ukf_tool sim --runs 30`)

Far-side auto route. The simulated robot has: 26 ms sensor latency, IMU leading by 4 ms,
1% / −0.8% wheel scale error, slip during hard acceleration, a ±12° beam cone, 3% blocked beams,
and a field 0.25 in bigger than configured. "Arrive" is the position error at the moment each move
stops, which is where the robot grabs or scores.

| | arrive mean | arrive p95 | NIS |
|---|---|---|---|
| Old setup, full speed | 1.39 in | 2.60 in | 0.86 |
| New setup, full speed | 1.07 in | 1.99 in | 0.91 |
| Old setup, 60% speed | 0.97 in | 1.75 in | |
| New setup, 60% speed | 0.65 in | 1.23 in | |

What's left at full speed is mostly braking slip just before arrival. Gentler braking helps in
the sim (`--amax 200`: 1.07 → 0.92 in). Consider a small `slew` in `lateral_controller`.
These numbers depend on the sim's made-up slip model; check them on the robot.

## Tuning on the real robot

1. **Calibrate.** Put the robot square to a wall, front sensor 6-10 in away, 30 in clear behind,
   room to spin. Uncomment `ukfCalibration();` in `opcontrol()` and run it (~50 s). No SD card
   needed: the run is recorded in the brain's RAM.
2. **Get the log.** When the brain says it's done, plug a USB cable into the **brain** (not the
   controller: the wireless link is far too slow), run `pros terminal > cal.txt`, and press A on
   the controller or tap the brain screen. It prints for ~25 s; wait for the `@L # end` line, then
   Ctrl-C. (With an SD card in, `/usd/ukf_log.csv` has the same log.)
3. **Fit.** `tools/ukf_tool fit cal.txt`. The first line says whether every row came through; if
   it reports dropped rows, print it again. The fit prints `imuLeadMs`, `sensorLatencyMs`, the
   wheel scale per speed and the drift per spin. Put the first two in `robotConfig()`. If the
   wheel reads long or short at *every* speed, fix `TRACKING_WHEEL_DIAMETER`. If only at high
   power, that's slip.
4. **Replay real autos.** Wrap the auto in `ukfRecordStart()` ... `ukfDumpRecording()` (same
   terminal steps as above), then `tools/ukf_tool replay run.txt`. It reports, per sensor, how many
   readings were offered, used and gated, the median NIS while moving and while parked (~0.45 is
   honest), and how much the pose still moved after each stop (smaller = corrected while driving).
   Try changes offline with `--set name=value` before flashing (e.g. `--set gateSigmas=4`,
   `--set useWhileMoving=0` to compare with the old behavior).
5. **Sensor range cap.** The 36 in `maxRange` keeps beams off goals, but in the sim it also leaves
   few usable readings. With the one-sided gate rejecting short reads, a longer cap on some
   sensors may now be safe. Try it in `replay` first.
