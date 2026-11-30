// UKF localization task: reads the sensors, runs loc::Localizer, and writes the pose into LemLib.
// Started by startUkf() in initialize() when USE_UKF is true (robot.h).

#include <cmath>
#include <cstdio>
#include <cstring>

#include "localization/localizer.hpp"
#include "robot.h"

namespace {

// Someone else calling chassis.setPose() (the auton start pose, distanceReset()) shows up as
// LemLib's pose moving away from what this task last wrote by more than the robot moved.
// When that happens the filter restarts from the new pose instead of overwriting it.
// LemLib's odometry runs on its own 10 ms timer, so it can be up to a loop ahead or behind
// (0.65 in at full speed, ~4 deg in a fast spin); the thresholds sit above that.
constexpr double kExternalJumpIn = 2.0;
constexpr double kExternalJumpDeg = 10.0;
// How unsure the filter starts out about a pose someone else set.
constexpr double kResetSigmaIn = 3.0; // big enough that the walls can pull a rough setPose into place
constexpr double kResetSigmaDeg = 0.5; // small: the IMU owns heading, the distance sensors only trim it

constexpr const char* kLogPath = "/usd/ukf_log.csv";

double wrap180(double deg) { return std::remainder(deg, 360.0); }

void logHeader(FILE* log, const loc::Localizer& localizer) {
    std::fprintf(log, "# boot\nt_ms,vertical_in,horizontal_in,imu_rot_deg");
    for (int i = 0; i < localizer.sensorCount(); i++) {
        const char* n = localizer.robot().sensors[i].name;
        std::fprintf(log, ",%s_mm,%s_conf,%s_status", n, n, n);
    }
    std::fprintf(log, ",x,y,heading,var_x,var_y,var_heading,event\n");
}

void logLine(FILE* log, const loc::RawInputs& in, const loc::Localizer& localizer, const char* event) {
    std::fprintf(log, "%u,%.4f,%.4f,%.4f", (unsigned)in.timeMs, in.verticalInches, in.horizontalInches,
                 in.imuRotationDeg);
    const loc::StepReport& r = localizer.report();
    for (int i = 0; i < localizer.sensorCount(); i++)
        std::fprintf(log, ",%d,%d,%s", in.distanceMm[i], in.confidence[i], loc::statusName(r.status[i]));
    const double(&P)[3][3] = localizer.filter().covariance();
    std::fprintf(log, ",%.3f,%.3f,%.3f,%.5g,%.5g,%.5g,%s\n", localizer.x(), localizer.y(), localizer.headingDeg(),
                 P[0][0], P[1][1], P[2][2], event);
}

} // namespace

// On from boot for now, to test how well the distance sensors correct the pose. Before a route
// calls setPose() the pose is just (0, 0, 0), so the filter pulls x/y toward what the walls say.
bool ukfEnabled = true;

void startUkf() {
    pros::Task task([]() {
        loc::RobotConfig cfg = loc::littleX();
        // LemLib already has the tracking wheel offsets (main.cpp); use its numbers so the two
        // can't disagree.
        cfg.odom.verticalWheelRight = vertical_tracking_wheel.getOffset();
        cfg.odom.horizontalWheelForward = horizontal_tracking_wheel.getOffset();
        loc::Localizer localizer(cfg, loc::Tuning{});
        // Same filter fed no distance readings: pure odometry with the same motion model, so the
        // terminal can show how far the distance sensors have moved the pose from odom alone.
        loc::Localizer odomOnly(cfg, loc::Tuning{});

        // ---- terminal: what this run is configured with, so a pasted log explains itself
        {
            const loc::Tuning& t = localizer.tuning();
            std::printf("[ukf cfg] wheels: vertical right %.2f, horizontal forward %.2f  field half %.2f\n",
                        cfg.odom.verticalWheelRight, cfg.odom.horizontalWheelForward, cfg.fieldHalf);
            for (int i = 0; i < localizer.sensorCount(); i++) {
                const loc::DistanceSensorConfig& s = cfg.sensors[i];
                std::printf("[ukf cfg] sensor %-5s right %.2f forward %.2f angle %.0f maxRange %.0f\n", s.name,
                            s.right, s.forward, s.angleDeg, s.maxRange);
            }
            std::printf("[ukf cfg] wheelVarPerRad %.1f\n", t.wheelVarPerRad);
            std::printf("[ukf cfg] wheelVarPerInch %.4f minPositionSigma %.2f distSigma %.2f/%.3f angleGain %.1f "
                        "maxIncidence %.0f gate %.1f lost %dms x%d  speedGate %.0fin/s %.0fdeg/s %dms\n",
                        t.wheelVarPerInch, t.minPositionSigma, t.distSigmaMin, t.distSigmaFrac, t.angleSigmaGain,
                        t.maxIncidenceDeg, t.gateSigmas, t.lostMs, t.lostMinSensors, t.maxSpeedInPerS,
                        t.maxTurnRateDegPerS, t.settleMs);
        }

        pros::Distance* devices[loc::kMaxSensors] = {};
        for (int i = 0; i < localizer.sensorCount(); i++) {
            devices[i] = distanceSensorFor(cfg.sensors[i].name);
            if (!devices[i])
                std::printf("UKF: no pros::Distance for \"%s\", add it to distanceSensorFor() in main.cpp\n",
                            cfg.sensors[i].name);
        }

        FILE* log = pros::usd::is_installed() ? std::fopen(kLogPath, "a") : nullptr;
        if (log) logHeader(log, localizer);

        lemlib::Pose written = chassis.getPose();
        localizer.reset(written.x, written.y, written.theta, kResetSigmaIn, kResetSigmaDeg);
        odomOnly.reset(written.x, written.y, written.theta, kResetSigmaIn, kResetSigmaDeg);

        loc::RawInputs prev;
        bool havePrev = false;
        int loops = 0, usedRecently = 0;
        // PROS terminal report: what the distance sensors did since the last line
        int termUsed = 0, termGated = 0, termMoving = 0, termOffered = 0;
        double termDx = 0, termDy = 0, termDh = 0, termMaxSpeed = 0;
        std::uint32_t termLastMs = pros::millis(), lastFastMs = 0;
        std::uint32_t wake = pros::millis();
        while (true) {
            pros::Task::delay_until(&wake, cfg.loopMs);

            loc::RawInputs in;
            in.timeMs = pros::millis();
            in.verticalInches = vertical_tracking_wheel.getDistanceTraveled();
            // LemLib's horizontal wheel counts up moving LEFT (odom.cpp: x += localX * -cos(heading));
            // the filter wants up = right, so flip it here.
            in.horizontalInches = -horizontal_tracking_wheel.getDistanceTraveled();
            in.imuRotationDeg = imu.get_rotation();
            for (int i = 0; i < localizer.sensorCount(); i++) {
                in.distanceMm[i] = devices[i] ? devices[i]->get() : loc::kDistanceNothing;
                in.confidence[i] = devices[i] ? devices[i]->get_confidence() : 0;
            }

            // Where LemLib should be now if nobody else touched it: what this task wrote last
            // loop, plus this loop's wheel and IMU motion (LemLib's own odometry adds that).
            double expectX = written.x, expectY = written.y, expectH = written.theta;
            if (havePrev) {
                double dV = in.verticalInches - prev.verticalInches;
                double dH = in.horizontalInches - prev.horizontalInches;
                double dRot = in.imuRotationDeg - prev.imuRotationDeg;
                if (std::isfinite(dV) && std::isfinite(dH) && std::isfinite(dRot)) {
                    double t = loc::degToRad(written.theta);
                    double right = dH; // already flipped to up = right where it's read above
                    // LemLib heading: 0 = +Y, clockwise. Forward is (sin t, cos t), right is (cos t, -sin t).
                    expectX += dV * std::sin(t) + right * std::cos(t);
                    expectY += dV * std::cos(t) - right * std::sin(t);
                    expectH += dRot;
                }
            }
            prev = in;
            havePrev = true;

            localizer.step(in);
            {
                loc::RawInputs blind = in;
                for (int i = 0; i < loc::kMaxSensors; i++) blind.distanceMm[i] = loc::kDistanceNothing;
                odomOnly.step(blind);
            }
            const char* event = "";

            lemlib::Pose lem = chassis.getPose();
            if (!ukfEnabled) {
                // Paused: LemLib's odometry runs on its own. Keep the filter sitting on LemLib's
                // pose so it picks up from there when it's turned back on.
                localizer.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                odomOnly.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                written = lem;
                event = "paused";
            } else if (std::hypot(lem.x - expectX, lem.y - expectY) > kExternalJumpIn ||
                       std::fabs(wrap180(lem.theta - expectH)) > kExternalJumpDeg) {
                localizer.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                odomOnly.reset(lem.x, lem.y, lem.theta, kResetSigmaIn, kResetSigmaDeg);
                written = lem;
                event = "external setPose";
            } else {
                // Keep LemLib's turn count (its heading isn't wrapped to 0-360).
                double theta = lem.theta + wrap180(localizer.headingDeg() - lem.theta);
                chassis.setPose(localizer.x(), localizer.y(), theta);
                // how far the distance sensors moved the pose this step
                termDx += localizer.report().corrX;
                termDy += localizer.report().corrY;
                termDh += localizer.report().corrHeadingDeg;
                written = {(float)localizer.x(), (float)localizer.y(), (float)theta};
                if (localizer.report().recovered) event = "lost recovery";
            }

            if (log) {
                logLine(log, in, localizer, event);
                if (loops % 100 == 0) std::fflush(log); // once a second
            }

            usedRecently += localizer.report().used;

            // ---- PROS terminal ------------------------------------------------------------
            // [ukf]    every 100 ms while moving (1 s parked): gate, what the sensors did, pose
            //          vs odom-only pose, uncertainty
            // [sens]   same rate: every sensor's raw reading, status, and what the filter expected
            // [move]   when each chassis motion ends: how long it took and where it ended
            // [event]  setPose / pause / lost recovery, the moment they happen
            {
                const loc::StepReport& r = localizer.report();
                for (int i = 0; i < localizer.sensorCount(); i++) {
                    loc::SensorStatus st = r.status[i];
                    if (st == loc::SensorStatus::Used) termUsed++, termOffered++;
                    else if (st == loc::SensorStatus::Gated) termGated++, termOffered++;
                    else if (st == loc::SensorStatus::Moving || st == loc::SensorStatus::Turning) termMoving++, termOffered++;
                }
                termMaxSpeed = std::fmax(termMaxSpeed, r.speedInPerS);
                double t = in.timeMs / 1000.0;

                if (event[0] && std::strcmp(event, "paused") != 0) {
                    std::printf("[event] %6.2fs %s  pose %6.1f %6.1f %6.1f\n", t, event, localizer.x(), localizer.y(),
                                localizer.headingDeg());
                }

                // motion end
                static bool wasMoving = false;
                static std::uint32_t moveStartMs = 0;
                bool moving = chassis.isInMotion();
                if (moving && !wasMoving) moveStartMs = in.timeMs;
                if (!moving && wasMoving) {
                    std::printf("[move]  %6.2fs ended after %.2fs  pose %6.1f %6.1f %6.1f  odom-only %6.1f %6.1f  "
                                "speed %.1f\n",
                                t, (in.timeMs - moveStartMs) / 1000.0, localizer.x(), localizer.y(),
                                localizer.headingDeg(), odomOnly.x(), odomOnly.y(), r.speedInPerS);
                }
                wasMoving = moving;

                if (r.speedInPerS > 1 || r.turnRateDegPerS > 5) lastFastMs = in.timeMs;
                bool active = in.timeMs - lastFastMs < 1000;
                // The PROS terminal drops and garbles output if it comes too fast, so: one combined,
                // compact line, built in a buffer and sent with a single call, at most every 250 ms.
                std::uint32_t every = active ? 250 : 1000;
                if (ukfEnabled && in.timeMs - termLastMs >= every) {
                    const double(&P)[3][3] = localizer.filter().covariance();
                    char line[320];
                    int n = std::snprintf(line, sizeof line,
                                          "[ukf] %.2f v%.0f %s u%d m%d g%d corr %+.1f %+.1f pose %.1f %.1f %.1f "
                                          "+-%.1f odom %.1f %.1f",
                                          t, termMaxSpeed, r.settled ? "OPEN" : "shut", termUsed, termMoving,
                                          termGated, termDx, termDy, localizer.x(), localizer.y(),
                                          localizer.headingDeg(), std::sqrt(P[0][0] + P[1][1]), odomOnly.x(),
                                          odomOnly.y());
                    // each sensor: name initial, reading (--- = none), expected, status code
                    //   u used  G gated  m moving  t turning  o out of range  c low confidence
                    //   n no reading  w waiting  s steep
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
                            n += std::snprintf(line + n, sizeof line - n, " | %c --- e%.1f %c", cfg.sensors[i].name[0],
                                               hit.distance, code);
                        else
                            n += std::snprintf(line + n, sizeof line - n, " | %c %.1f e%.1f %c", cfg.sensors[i].name[0],
                                               mm / 25.4, hit.distance, code);
                    }
                    std::puts(line);

                    termUsed = termGated = termMoving = termOffered = 0;
                    termDx = termDy = termDh = termMaxSpeed = 0;
                    termLastMs = in.timeMs;
                }
            }
            if (++loops % 10 == 0) {
                const double(&P)[3][3] = localizer.filter().covariance();
                screenPrint(SCREEN_LOCALIZATION, "UKF %s   %.1fin   %.1fdeg   used %d", ukfEnabled ? "on" : "off",
                            std::sqrt(P[0][0] + P[1][1]), loc::radToDeg(std::sqrt(P[2][2])), usedRecently);
                usedRecently = 0;
            }
        }
    });
}
