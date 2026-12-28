# UKF rework: what changed, and what to do now

Background and tuning details: `ukf_notes.md` (same folder). Nothing here is committed yet.

---

# Part 1: What changed

## The problem we were fixing
Autos were off by a couple of inches in real life, worse at speed, even though the old Python sim
said the pose should be close. Causes found:
1. **The walls were ignored while moving.** Every distance reading above 10 in/s was thrown away,
   so every move ran on odometry alone and only got corrected after stopping (after grabbing or
   scoring). The Python sim used the walls every step with no sensor delay, so it never showed this.
2. **Speed errors aren't random.** Wheels skid when accelerating and braking, and the IMU and wheels
   were sampled at slightly different times. A UKF only removes random error.
3. **The filter was too sure of itself.** After a fast move it could reject the readings that
   would fix it, and its "lost" recovery needed 2 sensors disagreeing for 1 s.
4. **The UKF and LemLib both wrote the whole pose every loop**, so motion got counted twice.
5. **Two different copies of the wheel offsets.** The old UKF config had -0.55 / -1.5 while main.cpp
   had -1.55 / -6.75.

## The UKF theory is the same
Still the same 3-state (x, y, heading) UKF: predict from tracking wheels + IMU, correct from
distance sensor readings against the expected wall distance. What changed is *what goes in*:

- **Walls used while driving.** Each reading is compared with where the robot *was* when the
  sensor took it (about 25 ms earlier, from a short odometry history). Readings whose distance is
  changing fast are trusted less. Only very fast spins (over 250 deg/s) are skipped.
- **One-sided outlier gate.** Something in the way can only make a reading short, so short
  surprises are rejected at 3 sigma, long ones only at 6 sigma.
- **Faster lost recovery.** 150 ms of 2 sensors disagreeing, or 1 sensor reading consistently long.
- **Speed-aware odometry noise.** Less trust in the wheels during hard acceleration and turns.
- **Beam angle limit 35 -> 20 deg.** Angled beams read short (about 9% at 30 deg), which dragged the
  pose off once readings were used while moving.
- **IMU lined up with the wheels in time** (`imuLeadMs`). Wheels and IMU now sample every 5 ms.
- **Only corrections go into LemLib.** LemLib's odometry still moves the pose; the UKF adds what the
  walls changed. While parked, the whole UKF pose is written.
- **Optional wheel scale learning** is built but **off**. In the sim it learned wrong values
  because slip and scale error look the same.

## Robot config is in one place: `src/main.cpp`
- `DISTANCE_SENSORS` table: one row per sensor (device, name, right, forward, angle, max range).
- `robotConfig()`: field size, robot size, `sensorLatencyMs`, `imuLeadMs`, loop time.
- Wheel offsets are read from the `lemlib::TrackingWheel` objects, so there's only one copy.
- Filter tuning knobs (not hardware) stay in `loc::Tuning` in `include/localization/robot_config.hpp`.
- The UKF, `distanceReset()`, `offsetTuner()` and `sensorNoiseTest()` all read the same config.

## New tools
- **`ukfCalibration()`** (`src/lib/ukf_calibration.cpp`), about 50 s:
  - drives back 20 in and forward 20 in at power 50, 90 and 127, sitting still 1.5 s around each drive
  - spins 720 deg each way at each power, turning back to face the wall after each spin
  - labels each part in the log for `ukf_tool fit`
- **No SD card needed.** `ukfRecordStart()` records the log in the brain's RAM (up to about 3 min).
  `ukfDumpRecording()` prints it slowly to the PROS terminal afterwards. Each line starts with `@L`.
  An SD card, if one is in, still gets the same log.
- **`tools/ukf_tool`** (laptop only, build with `make -C tools`):
  - `sim`: realistic simulated autos (sensor delay, slip, beam cone, blocked beams); compares old vs new
  - `fit cal.txt`: measures `sensorLatencyMs`, `imuLeadMs`, wheel scale per speed, spin drift
  - `replay run.txt`: runs a real log through the filter and reports how it did; `--set name=value`
    tries tuning changes without flashing
  - reads saved terminal captures (keeps only the last printout in a file, and warns about dropped lines)

## Sim results (arrival error, the moment each move stops)

| | Old | New |
|---|---|---|
| Full speed, average | 1.39 in | 1.07 in |
| Full speed, worst 5% | 2.60 in | 1.99 in |
| 60% speed, average | 0.97 in | 0.65 in |

These come from the sim, not the robot. The slip model is a guess. What's left at full speed is
mostly slip while braking; gentler braking helped in the sim (1.07 -> 0.92 in).

## Facts worth remembering
- **Distance sensor offsets don't affect calibration.** The routine drives on wheels + IMU only, and
  the numbers it measures use *changes* in the front reading, so offsets cancel. Changing offsets in
  main.cpp does **not** mean recalibrating.
- **Recalibrate** if you move or swap the tracking wheels or IMU, change the wheel diameter, or swap
  the distance sensor.
- **The calibration doesn't find sensor offsets.** Measure them or use `offsetTuner()`.
- **Replay uses the offsets saved in the log**, not current main.cpp. New offsets need a new log.
- **Old logs** (before this change) can't be replayed: they don't contain the config.
- **The latency fit reads a bit low on purpose.** It measures the delay relative to the wheels,
  which is what the filter needs. In the sim it was within 3-4 ms of the right value, give or take 5 ms.
- **Log files can be overwritten:**
  - `pros terminal > cal.txt` replaces an existing `cal.txt`, so use a new name each run.
  - Each `ukfRecordStart()` (and each calibration) clears the RAM recording, and so does turning
    the brain off. Print a run before starting the next.
  - The SD card never loses anything: each boot adds a section, and `--run N` picks one.

## Not changed
- PID settings / slew: untouched (a small `slew` in `lateral_controller` is worth trying, see Part 2).
- The Python repo `~/ukfwithpython`: untouched; `tools/ukf_tool sim` replaces it.
- Nothing is committed.

---

# Part 2: What you have to do now

## 1. Flash and sanity check
- [ ] Build and upload as usual.
- [ ] Open the PROS terminal and check the `[ukf cfg]` lines: wheel offsets, sensor positions and
      angles should match the robot. If a sensor says `no pros::Distance for "..."`, its name in
      `DISTANCE_SENSORS` is wrong.
- [ ] Check the sensor offsets in `DISTANCE_SENSORS` are right (measure, or `offsetTuner()`).

## 2. Set up the calibration
- [ ] Robot square to a flat field wall, **front** distance sensor facing it, **6-10 in** away.
- [ ] At least **30 in clear behind** (it backs up 20 in). Nothing near the front beam or the sides.
- [ ] **Check spin clearance first:** it spins 720 deg right at the start spot. Turn the robot by
      hand there and make sure no corner hits the wall. If it does, start nearer 10 in.
      (Or ask Claude to make it back up ~12 in before the spins.)
- [ ] Uncomment `ukfCalibration();` in `opcontrol()` in main.cpp, flash.

## 3. Run it and get the log
- [ ] Start opcontrol, stand clear, wait about 50 s until the brain says it's done.
- [ ] Plug a USB cable into the **brain** (not the controller: wireless is far too slow).
- [ ] On the laptop: `pros terminal > cal1.txt` (new file name each run).
- [ ] Press **A** on the controller (or tap the brain screen). Wait about 25 s for the `@L # end`
      line, then Ctrl-C.
- [ ] Press **B** to finish (A prints again if needed).

## 4. Fit and enter the numbers
- [ ] `make -C tools` (once), then `tools/ukf_tool fit cal1.txt`.
- [ ] First line should say `all N rows came through`. If it warns about dropped rows, press A again
      and capture again. If it keeps dropping, slow down printing: the 20 ms pause in
      `ukfDumpRecording()` in `src/lib/localization/ukf_task.cpp`.
- [ ] Put `sensorLatencyMs` and `imuLeadMs` into `robotConfig()` in main.cpp.
- [ ] Wheel scale: if the wheel reads long or short at **every** speed, fix
      `TRACKING_WHEEL_DIAMETER`. If only at high power, that's slip; leave it.
- [ ] Comment `ukfCalibration();` back out.

## 5. Test real autos
- [ ] Call `ukfRecordStart()` before the route and `ukfDumpRecording()` after it.
- [ ] Capture with `pros terminal > auto1.txt`, then `tools/ukf_tool replay auto1.txt`.
- [ ] Look at: readings used vs gated per sensor, NIS (~0.45 parked is honest), and how much the
      pose still moves after each stop (smaller = corrected while driving).
- [ ] Compare with the old behavior: `tools/ukf_tool replay auto1.txt --set useWhileMoving=0`.
- [ ] Check on the field: does the robot arrive where the auto says it should?

## 6. Optional, once the basics work
- [ ] Try a small `slew` in `lateral_controller` (gentler braking helped in the sim).
- [ ] Try a longer `maxRange` than 36 in on some sensors (test in `replay` first).
- [ ] Commit when happy.

## Offers still open (ask Claude)
- Make calibration back up ~12 in before the spins, so it can't hit the wall.
- Add a `replay` option to try different sensor offsets on an old log.
