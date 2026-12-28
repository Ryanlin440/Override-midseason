/*
 * The position tracker (UKF) running in the background: reads the sensors, runs the tracker,
 * and passes its fixes on to LemLib. Started by startUkf() in initialize() when USE_UKF is true (robot.h).
 *
 * How the position gets into LemLib: LemLib keeps tracking the wheels and IMU on its own every
 * 10 ms. This code only adds what the distance sensors changed (the tracker's position minus where
 * it would have been from the wheels alone). Writing the tracker's whole position instead would
 * fight with LemLib: anything LemLib added since we read the sensors would be counted twice, so
 * while driving the position the robot steers by would run up to a loop ahead.
 * While the robot is parked, the tracker's whole position is written, which also clears up any
 * slow drift between the two.
 * Around reading and writing LemLib's position, this code briefly makes itself more important
 * than LemLib's tracking, so LemLib can't sneak in between (everything else, like SD card writes,
 * runs at normal importance).
 */

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "localization/localizer.hpp"
#include "robot.h"

namespace {

/* If someone else moves LemLib's position (chassis.setPose() for the auton start spot, or
   distanceReset()), LemLib's position suddenly won't match the tracker's guess. When that happens
   the tracker starts over from the new spot instead of overwriting it. LemLib's tracking runs on
   its own timer, so it can be up to a loop ahead or behind (0.65 in at full speed, about 4 degrees
   in a fast spin); these limits are set above that. */
constexpr double kExternalJumpIn = 2.0;   /* inches */
constexpr double kExternalJumpDeg = 10.0; /* degrees */
/* How unsure the tracker starts out about a position someone else set. */
constexpr double kResetSigmaIn = 3.0;  /* big enough that the walls can pull a rough starting spot into place */
constexpr double kResetSigmaDeg = 0.5; /* small: the IMU is in charge of heading, the distance sensors only fine-tune it */
/* "Parked": slower than these, the tracker's whole position is written instead of just this loop's fix. */
constexpr double kParkedInPerS = 1.0;
constexpr double kParkedDegPerS = 5.0;

constexpr const char* kLogPath = "/usd/ukf_log.csv";

/* Keeps an angle in degrees between -180 and +180. */
double wrap180(double deg) { return std::remainder(deg, 360.0); }

/* A label waiting to be written in the log's "event" column on the next loop (set by ukfMark()),
   and a lock so two parts of the program don't change it at the same time. */
pros::Mutex markMutex;
char pendingMark[32] = "";

/* ---- Where the log goes: the SD card (if there is one) and/or a recording kept in memory
   (ukfRecordStart), which ukfDumpRecording() prints to the computer afterwards. Printing live
   can't keep up with 100 lines a second, so a recording is printed slowly once the robot stops. */
constexpr std::size_t kRecMaxBytes = 4u << 20; /* recording size limit, about 3 minutes of log */
pros::Mutex recMutex;
std::string recBuf;
bool recording = false;
bool recWantHeader = false;
bool termQuiet = false; /* true while printing a recording, so other [ukf] lines don't land in the middle of it */

/* Writes a piece of text to the SD card log (if open) and/or the in-memory recording
   (if recording and there's still room). */
void emit(FILE* log, bool rec, const char* text) {
    if (log) std::fputs(text, log);
    if (rec && recBuf.size() < kRecMaxBytes) recBuf += text;
}

/* Writes the top of a log: the robot's measurements (field size, robot size, wheel spots, timing,
   each sensor) and then the column names. The settings go in the log so tools/ukf_tool can replay
   it later with the exact same numbers. */
void logHeader(FILE* log, bool rec, const loc::Localizer& localizer) {
    const loc::RobotConfig& c = localizer.robot();
    char b[256];
    emit(log, rec, "# boot\n");
    std::snprintf(b, sizeof b, "# cfg field_half %.4f\n# cfg robot_size %.3f %.3f\n", c.fieldHalf, c.robotWidth,
                  c.robotLength);
    emit(log, rec, b);
    std::snprintf(b, sizeof b, "# cfg wheels %.4f %.4f\n", c.odom.verticalWheelRight, c.odom.horizontalWheelForward);
    emit(log, rec, b);
    std::snprintf(b, sizeof b, "# cfg timing %.2f %.2f %d\n", c.sensorLatencyMs, c.imuLeadMs, c.loopMs);
    emit(log, rec, b);
    for (const loc::DistanceSensorConfig& s : c.sensors) {
        std::snprintf(b, sizeof b, "# cfg sensor %s %.4f %.4f %.3f %.3f\n", s.name, s.right, s.forward, s.angleDeg,
                      s.maxRange);
        emit(log, rec, b);
    }
    emit(log, rec, "t_ms,vertical_in,horizontal_in,imu_rot_deg");
    for (int i = 0; i < localizer.sensorCount(); i++) {
        const char* n = c.sensors[i].name;
        std::snprintf(b, sizeof b, ",%s_mm,%s_conf,%s_status", n, n, n);
        emit(log, rec, b);
    }
    emit(log, rec, ",x,y,heading,var_x,var_y,var_heading,scale_v,scale_h,speed,event\n");
}

/* Writes one row of the log for this loop: time, raw wheel and IMU numbers, each distance sensor's
   reading, how sure it was and what happened to it, then the tracker's position, how unsure it is,
   the wheel size guesses, speed, and any event label. */
void logLine(FILE* log, bool rec, const loc::RawInputs& in, const loc::Localizer& localizer, const char* event) {
    char b[512];
    int n = std::snprintf(b, sizeof b, "%u,%.4f,%.4f,%.4f", (unsigned)in.timeMs, in.verticalInches,
                          in.horizontalInches, in.imuRotationDeg);
    const loc::StepReport& r = localizer.report();
    for (int i = 0; i < localizer.sensorCount() && n < (int)sizeof b; i++)
        n += std::snprintf(b + n, sizeof b - n, ",%d,%d,%s", in.distanceMm[i], in.confidence[i],
                           loc::statusName(r.status[i]));
    const auto& P = localizer.filter().covariance();
    if (n < (int)sizeof b)
        std::snprintf(b + n, sizeof b - n, ",%.3f,%.3f,%.3f,%.5g,%.5g,%.5g,%.5f,%.5f,%.1f,%s\n", localizer.x(),
                      localizer.y(), localizer.headingDeg(), P[0][0], P[1][1], P[2][2],
                      localizer.filter().scaleVertical(), localizer.filter().scaleHorizontal(), r.speedInPerS, event);
    emit(log, rec, b);
}

} // namespace

/* Turns the position tracker on or off. On from the start for now, to test how well the distance
   sensors fix the position. Before a route sets a starting spot, the position is just (0, 0, 0),
   so the tracker pulls x and y toward whatever the walls say. */
bool ukfEnabled = true;

/* Saves a label (like "auton start") to be written in the log on the next loop, so you can find
   that moment later. */
void ukfMark(const char* label) {
    markMutex.take();
    std::snprintf(pendingMark, sizeof pendingMark, "%s", label);
    markMutex.give();
}

/* Starts a fresh recording of the log in the robot's memory. The column names get added at the
   start on the next loop. */
void ukfRecordStart() {
    recMutex.take();
    recBuf.clear();
    recBuf.reserve(1u << 20);
    recWantHeader = true;
    recording = true;
    recMutex.give();
}

/* Stops adding to the recording (what's already recorded is kept). */
void ukfRecordStop() {
    recMutex.take();
    recording = false;
    recMutex.give();
}

/* Stops the recording and prints all of it to the computer, line by line. Every line starts with
   "@L " so tools/ukf_tool can pick them out of a saved terminal session. It's sent in small pieces
   with short pauses (about 25 KB a second, so a 50 second test takes about 25 seconds to print)
   because the terminal drops text that comes too fast. Other tracker printing is paused meanwhile. */
void ukfDumpRecording() {
    ukfRecordStop();
    termQuiet = true;
    pros::delay(300); /* let anything already printing finish */
    std::printf("\n@L # ukf recording: %u bytes\n", (unsigned)recBuf.size());
    std::size_t pos = 0, sentSincePause = 0;
    int lines = 0;
    while (pos < recBuf.size()) {
        std::size_t end = recBuf.find('\n', pos);
        if (end == std::string::npos) end = recBuf.size();
        std::printf("@L %.*s\n", (int)(end - pos), recBuf.data() + pos);
        if (recBuf.compare(pos, 2, "# ") != 0 && recBuf.compare(pos, 4, "t_ms") != 0) lines++;
        sentSincePause += end - pos + 4;
        pos = end + 1;
        if (sentSincePause >= 512) {
            std::fflush(stdout);
            pros::delay(20);
            sentSincePause = 0;
        }
    }
    std::printf("@L # end %d rows\n", lines);
    std::fflush(stdout);
    termQuiet = false;
}

/* Starts the position tracker running in the background, forever. See the function below for what
   it does each loop. */
void startUkf() {
    pros::Task task(
        /* The background loop for the position tracker.
           Setup: makes two trackers, the real one and a "wheels only" copy that never gets distance
           readings (so the screen can show how much the distance sensors changed things). Asks
           the wheel sensors and IMU for fresher readings, prints the settings so a saved log
           explains itself, finds each distance sensor, opens the SD card log, and starts both
           trackers at LemLib's current position.
           Every 10 ms:
             - reads the wheels, IMU and distance sensors and runs both trackers
             - picks up any label from ukfMark()
             - then, with LemLib briefly locked out:
                 if the tracker is turned off, it just follows LemLib's position so it's ready when
                 turned back on;
                 if someone else moved LemLib's position, it starts over from there;
                 otherwise it writes its fix into LemLib (the whole position when parked, or just
                 what the distance sensors changed while moving), keeping LemLib's count of full turns
             - writes a log line, and saves the SD card about once a second
             - prints to the computer: [event] when something happens, [move] when each drive
               motion ends (how long it took and where it ended), and a [ukf] summary every 250 ms
               while moving (every second while parked), all in one line because the terminal
               garbles text that comes too fast
             - every 100 ms, shows on the brain screen whether it's on, how unsure it is, and how
               many readings it used */
        []() {
            loc::RobotConfig cfg = loc::robotConfig();
            loc::Localizer localizer(cfg, loc::Tuning{});
            loc::Localizer odomOnly(cfg, loc::Tuning{});

            vertical_rotation_sensor.set_data_rate(5);
            horizontal_rotation_sensor.set_data_rate(5);
            imu.set_data_rate(5);

            {
                const loc::Tuning& t = localizer.tuning();
                std::printf("[ukf cfg] wheels: vertical right %.2f, horizontal forward %.2f  field half %.2f  "
                            "latency %.0fms imuLead %.0fms\n",
                            cfg.odom.verticalWheelRight, cfg.odom.horizontalWheelForward, cfg.fieldHalf,
                            cfg.sensorLatencyMs, cfg.imuLeadMs);
                for (int i = 0; i < localizer.sensorCount(); i++) {
                    const loc::DistanceSensorConfig& s = cfg.sensors[i];
                    std::printf("[ukf cfg] sensor %-5s right %.2f forward %.2f angle %.0f maxRange %.0f\n", s.name,
                                s.right, s.forward, s.angleDeg, s.maxRange);
                }
                std::printf("[ukf cfg] wheelVarPerInch %.4f perAccel %.1e perRad %.3f minPosSigma %.2f "
                            "distSigma %.2f/%.3f angleGain %.1f maxIncidence %.0f gate %.1f/%.1f lost nis>%.0f "
                            "%dms x%d  %s  scaleStates %s\n",
                            t.wheelVarPerInch, t.wheelVarPerInchPerAccel, t.wheelVarPerRad, t.minPositionSigma,
                            t.distSigmaMin, t.distSigmaFrac, t.angleSigmaGain, t.maxIncidenceDeg, t.gateSigmas,
                            t.gateLongSigmas, t.lostNis, t.lostMs, t.lostMinSensors,
                            t.useWhileMoving ? "walls while moving" : "OLD speed gate",
                            t.estimateWheelScale ? "on" : "off");
            }

            pros::Distance* devices[loc::kMaxSensors] = {};
            for (int i = 0; i < localizer.sensorCount(); i++) {
                devices[i] = distanceSensorFor(cfg.sensors[i].name);
                if (!devices[i])
                    std::printf("UKF: no pros::Distance for \"%s\", add it to DISTANCE_SENSORS in main.cpp\n",
                                cfg.sensors[i].name);
            }

            FILE* log = pros::usd::is_installed() ? std::fopen(kLogPath, "a") : nullptr;
            if (log) logHeader(log, false, localizer);

            lemlib::Pose start = chassis.getPose();
            localizer.reset(start.x, start.y, start.theta, kResetSigmaIn, kResetSigmaDeg);
            odomOnly.reset(start.x, start.y, start.theta, kResetSigmaIn, kResetSigmaDeg);

            int loops = 0, usedRecently = 0;
            /* running totals for the next [ukf] line printed to the computer */
            int termUsed = 0, termGated = 0, termMoving = 0;
            double termDx = 0, termDy = 0, termMaxSpeed = 0;
            std::uint32_t termLastMs = pros::millis(), lastFastMs = 0;
            std::uint32_t wake = pros::millis();
            char event[48];
            while (true) {
                pros::Task::delay_until(&wake, cfg.loopMs);

                loc::RawInputs in;
                in.timeMs = pros::millis();
                in.verticalInches = vertical_tracking_wheel.getDistanceTraveled();
                /* LemLib's sideways wheel counts up moving LEFT (odom.cpp: x += localX * -cos(heading));
                   the tracker wants up = right, so it's flipped here. */
                in.horizontalInches = -horizontal_tracking_wheel.getDistanceTraveled();
                in.imuRotationDeg = imu.get_rotation();
                for (int i = 0; i < localizer.sensorCount(); i++) {
                    in.distanceMm[i] = devices[i] ? devices[i]->get() : loc::kDistanceNothing;
                    in.confidence[i] = devices[i] ? devices[i]->get_confidence() : 0;
                }

                localizer.step(in);
                {
                    loc::RawInputs blind = in;
                    for (int i = 0; i < loc::kMaxSensors; i++) blind.distanceMm[i] = loc::kDistanceNothing;
                    odomOnly.step(blind);
                }
                event[0] = 0;
                markMutex.take();
                if (pendingMark[0]) {
                    std::snprintf(event, sizeof event, "%s", pendingMark);
                    pendingMark[0] = 0;
                }
                markMutex.give();
                /* Adds a word to this loop's event label (with a space if there's already one). */
                auto addEvent = [&](const char* e) {
                    std::size_t n = std::strlen(event);
                    std::snprintf(event + n, sizeof event - n, "%s%s", n ? " " : "", e);
                };

                const loc::StepReport& r = localizer.report();
                pros::Task self = pros::Task::current();
                self.set_priority(TASK_PRIORITY_DEFAULT + 1); /* keeps LemLib from running between reading and writing the position below */
                lemlib::Pose lem = chassis.getPose();
                if (!ukfEnabled) {
                    localizer.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                    odomOnly.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                    addEvent("paused");
                } else if (std::hypot(lem.x - localizer.predictedX(), lem.y - localizer.predictedY()) > kExternalJumpIn ||
                           std::fabs(wrap180(lem.theta - localizer.predictedHeadingDeg())) > kExternalJumpDeg) {
                    localizer.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                    odomOnly.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                    addEvent("external setPose");
                } else {
                    bool parked = r.speedInPerS < kParkedInPerS && r.turnRateDegPerS < kParkedDegPerS;
                    double x, y, h;
                    if (parked) {
                        x = localizer.x(), y = localizer.y(), h = localizer.headingDeg();
                    } else {
                        x = lem.x + (localizer.x() - localizer.predictedX());
                        y = lem.y + (localizer.y() - localizer.predictedY());
                        h = lem.theta + wrap180(localizer.headingDeg() - localizer.predictedHeadingDeg());
                    }
                    double theta = lem.theta + wrap180(h - lem.theta);
                    chassis.setPose(x, y, theta);
                    termDx += r.corrX;
                    termDy += r.corrY;
                    if (r.recovered) addEvent("lost recovery");
                }
                self.set_priority(TASK_PRIORITY_DEFAULT);

                recMutex.take();
                if (recording && recWantHeader) {
                    logHeader(nullptr, true, localizer);
                    recWantHeader = false;
                }
                logLine(log, recording, in, localizer, event);
                recMutex.give();
                if (log && loops % 100 == 0) std::fflush(log); /* save the SD card about once a second */

                usedRecently += r.used;

                {
                    for (int i = 0; i < localizer.sensorCount(); i++) {
                        loc::SensorStatus st = r.status[i];
                        if (st == loc::SensorStatus::Used) termUsed++;
                        else if (st == loc::SensorStatus::Gated) termGated++;
                        else if (st == loc::SensorStatus::Moving || st == loc::SensorStatus::Turning) termMoving++;
                    }
                    termMaxSpeed = std::fmax(termMaxSpeed, r.speedInPerS);
                    double t = in.timeMs / 1000.0;

                    if (event[0] && std::strcmp(event, "paused") != 0 && !termQuiet) {
                        std::printf("[event] %6.2fs %s  pose %6.1f %6.1f %6.1f\n", t, event, localizer.x(),
                                    localizer.y(), localizer.headingDeg());
                    }

                    static bool wasMoving = false;
                    static std::uint32_t moveStartMs = 0;
                    bool moving = chassis.isInMotion();
                    if (moving && !wasMoving) moveStartMs = in.timeMs;
                    if (!moving && wasMoving && !termQuiet) {
                        std::printf("[move]  %6.2fs ended after %.2fs  pose %6.1f %6.1f %6.1f  odom-only %6.1f %6.1f  "
                                    "speed %.1f\n",
                                    t, (in.timeMs - moveStartMs) / 1000.0, localizer.x(), localizer.y(),
                                    localizer.headingDeg(), odomOnly.x(), odomOnly.y(), r.speedInPerS);
                    }
                    wasMoving = moving;

                    if (r.speedInPerS > 1 || r.turnRateDegPerS > 5) lastFastMs = in.timeMs;
                    bool active = in.timeMs - lastFastMs < 1000;
                    std::uint32_t every = active ? 250 : 1000;
                    if (ukfEnabled && !termQuiet && in.timeMs - termLastMs >= every) {
                        const auto& P = localizer.filter().covariance();
                        char line[360];
                        int n = std::snprintf(line, sizeof line,
                                              "[ukf] %.2f v%.0f u%d m%d g%d corr %+.1f %+.1f pose %.1f %.1f %.1f "
                                              "+-%.1f odom %.1f %.1f s%+.3f/%+.3f",
                                              t, termMaxSpeed, termUsed, termMoving, termGated, termDx, termDy,
                                              localizer.x(), localizer.y(), localizer.headingDeg(),
                                              std::sqrt(P[0][0] + P[1][1]), odomOnly.x(), odomOnly.y(),
                                              localizer.filter().scaleVertical(), localizer.filter().scaleHorizontal());
                        /* For each sensor: first letter of its name, its reading (--- = none), what was
                           expected, and a letter for what happened:
                             u used  G thrown out  m moving  t turning  o out of range  c not sure
                             n no reading  w waiting  s too slanted */
                        for (int i = 0; i < localizer.sensorCount() && n < (int)sizeof line - 32; i++) {
                            int mm = in.distanceMm[i];
                            loc::RayHit hit = localizer.filter().expected(localizer.filter().state(), i);
                            char code = '?';
                            switch (r.status[i]) {
                                case loc::SensorStatus::Used: code = 'u'; break;
                                case loc::SensorStatus::NoReading: code = 'n'; break;
                                case loc::SensorStatus::LowConfidence: code = 'c'; break;
                                case loc::SensorStatus::OutOfRange: code = 'o'; break;
                                case loc::SensorStatus::Waiting: code = 'w'; break;
                                case loc::SensorStatus::Turning: code = 't'; break;
                                case loc::SensorStatus::Moving: code = 'm'; break;
                                case loc::SensorStatus::Steep: code = 's'; break;
                                case loc::SensorStatus::Gated: code = 'G'; break;
                            }
                            if (mm <= 0 || mm >= loc::kDistanceNothing)
                                n += std::snprintf(line + n, sizeof line - n, " | %c --- e%.1f %c",
                                                   cfg.sensors[i].name[0], hit.distance, code);
                            else
                                n += std::snprintf(line + n, sizeof line - n, " | %c %.1f e%.1f %c",
                                                   cfg.sensors[i].name[0], mm / 25.4, hit.distance, code);
                        }
                        std::puts(line);

                        termUsed = termGated = termMoving = 0;
                        termDx = termDy = termMaxSpeed = 0;
                        termLastMs = in.timeMs;
                    }
                }
                if (++loops % 10 == 0) {
                    const auto& P = localizer.filter().covariance();
                    screenPrint(SCREEN_LOCALIZATION, "UKF %s   %.1fin   %.1fdeg   used %d", ukfEnabled ? "on" : "off",
                                std::sqrt(P[0][0] + P[1][1]), loc::radToDeg(std::sqrt(P[2][2])), usedRecently);
                    usedRecently = 0;
                }
            }
        },
        TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "ukf");
}
