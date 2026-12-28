/* Distance sensor offset tuner.
   Each distance sensor sits somewhere on the robot, a little forward/back and left/right of the
   robot's center. The robot needs to know exactly where, or its wall readings will be off. This
   tool measures that for you.

   How to use it:
   1. Place the robot so its center (the point the tracking uses, not always the middle of the
      frame) sits exactly at a known spot on the field, lined up straight with the walls.
   2. Call offsetTuner(x, y, heading) from driver control, for example offsetTuner(0, 48, 90)
      with the robot on the 48-inch tile line facing the right wall.
   3. Try to have each sensor you are tuning close to its wall (under about 30 inches).
      Readings are much more accurate up close.
   Controller buttons: A = go to the next sensor, B = quit and print the new numbers to the computer.

   When the robot is lined up straight, only the distance along the sensor's beam matters
   (forward/back for front and back sensors, left/right for side sensors), so that is the one
   number it works out for each sensor.

   It uses the same math as distance_reset.cpp, just backwards: instead of using the known sensor
   position to find the robot, it uses the known robot position to find the sensor. Starting
   numbers come from robotConfig() in main.cpp. Copy the results back into the sensor table there,
   since the position tracker, distanceReset() and this tool all use it. */

#include <cmath>
#include <cstdio>

#include "localization/robot_config.hpp"
#include "robot.h"

/* True while this tool is running. Other code checks it so it doesn't write over the controller screen. */
bool tuningToolActive = false;

namespace {

constexpr int kAverageLoops = 50; /* averages about 1 second of readings (the sensor updates about every 33 ms) */
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double kMaxIncidenceDeg = 35.0; /* if the beam hits the wall more slanted than this, don't trust it. Same as MAX_INCIDENCE_DEG in distance_reset.cpp */

/* The answer for one sensor: the new number, which wall it hit, and how much to trust it. */
struct Solution {
    bool valid = false;
    bool isForward = false; /* true = it worked out the forward/back number, false = the left/right number */
    bool hitsXWall = false; /* true = beam hits the left or right wall, false = the top or bottom wall */
    double offset = 0;
    double expected = 0;    /* what the sensor should read with the current numbers, in inches */
    double incidence = 0;   /* how slanted the beam hits the wall, in degrees (0 = straight on) */
};

/* Works out where the sensor must be on the robot so that its reading (d, in inches) matches
   the robot sitting exactly at (x, y) facing headingDeg.
   First it figures out which wall the beam is pointing at and what the reading should be.
   Then it solves for the one sensor position number that matters at this angle
   (forward/back or left/right), keeping the other one as it is now. */
Solution solveOffset(const loc::DistanceSensorConfig& s, double d, double x, double y, double headingDeg,
                     double fieldHalf) {
    Solution out;
    double t = headingDeg * DEG_TO_RAD;
    double c = std::cos(t), sn = std::sin(t);
    double a = t + s.angleDeg * DEG_TO_RAD;
    double dirX = std::sin(a), dirY = std::cos(a);

    double sx = x + s.right * c + s.forward * sn;
    double sy = y - s.right * sn + s.forward * c;
    double tX = INFINITY, tY = INFINITY;
    if (dirX > 1e-9) tX = (fieldHalf - sx) / dirX;
    else if (dirX < -1e-9) tX = (-fieldHalf - sx) / dirX;
    if (dirY > 1e-9) tY = (fieldHalf - sy) / dirY;
    else if (dirY < -1e-9) tY = (-fieldHalf - sy) / dirY;
    out.hitsXWall = tX < tY;
    out.expected = out.hitsXWall ? tX : tY;
    out.incidence = std::acos(std::fmin(1.0, std::fabs(out.hitsXWall ? dirX : dirY))) / DEG_TO_RAD;
    if (!(out.expected > 0)) return out;

    double rhs = out.hitsXWall ? (dirX > 0 ? fieldHalf : -fieldHalf) - d * dirX - x
                               : (dirY > 0 ? fieldHalf : -fieldHalf) - d * dirY - y;
    double rightCoef = out.hitsXWall ? c : -sn;
    double forwardCoef = out.hitsXWall ? sn : c;
    if (std::fabs(forwardCoef) >= std::fabs(rightCoef)) {
        out.isForward = true;
        out.offset = (rhs - s.right * rightCoef) / forwardCoef;
    } else {
        out.isForward = false;
        out.offset = (rhs - s.forward * forwardCoef) / rightCoef;
    }
    out.valid = std::isfinite(out.offset);
    return out;
}

} /* namespace */

/* The main tuning screen. Reads the chosen distance sensor over and over, averages about a
   second of readings, and shows the new sensor position on the controller and brain screen.
   A switches sensors, B quits. When you quit it prints a table of all sensors with the new
   numbers filled in, ready to paste into robotConfig() in main.cpp.
   Marks on the controller: "!" means the reading is farther than the sensor's useful range,
   "/" means the beam hits the wall too slanted to trust (those readings are not saved). */
void offsetTuner(double x, double y, double headingDeg) {
    loc::RobotConfig cfg = loc::robotConfig();
    int count = (int)cfg.sensors.size();
    if (count == 0) return;

    headingDeg = std::fmod(headingDeg, 360.0);
    if (headingDeg < 0) headingDeg += 360.0;

    tuningToolActive = true;
    int sensor = 0;
    Solution best[16];

    double history[kAverageLoops] = {};
    int historyCount = 0, historyNext = 0;
    uint32_t lastPrint = 0;
    int printLine = 0;
    controller.clear();
    pros::delay(60);

    while (!controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        uint32_t now = pros::millis();

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            sensor = (sensor + 1) % count;
            historyCount = historyNext = 0;
        }

        loc::DistanceSensorConfig& s = cfg.sensors[sensor];
        pros::Distance* device = distanceSensorFor(s.name);
        int mm = device ? device->get() : PROS_ERR;
        if (mm > 0 && mm < 9999 && mm != PROS_ERR) {
            history[historyNext] = mm / 25.4;
            historyNext = (historyNext + 1) % kAverageLoops;
            if (historyCount < kAverageLoops) historyCount++;
        }
        double d = -1;
        if (historyCount > 0) {
            d = 0;
            for (int i = 0; i < historyCount; i++) d += history[i];
            d /= historyCount;
        }

        Solution sol;
        if (d >= 0) sol = solveOffset(s, d, x, y, headingDeg, cfg.fieldHalf);
        bool steep = sol.incidence > kMaxIncidenceDeg;
        if (sol.valid && !steep && sensor < 16) best[sensor] = sol;
        double current = sol.isForward ? s.forward : s.right;
        const char* warn = steep ? "/" : d > s.maxRange ? "!" : " ";

        /* The controller ignores screen updates sent closer than about 50 ms apart,
           so only one line is updated at a time. Don't speed this up. */
        if (now - lastPrint >= 60) {
            lastPrint = now;
            if (printLine == 0) {
                if (sol.valid) controller.print(0, 0, "%-5s %s %7.3f ", s.name, sol.isForward ? "fwd" : "rgt", sol.offset);
                else controller.print(0, 0, "%-5s no reading  ", s.name);
            } else if (printLine == 1) {
                controller.print(1, 0, "%s wall exp%6.2f ", sol.hitsXWall ? "x" : "y", sol.expected);
            } else {
                controller.print(2, 0, "d%6.2f was%6.2f%s", d, current, warn);
            }
            printLine = (printLine + 1) % 3;
        }
        if (sol.valid) {
            screenPrint(5, "TUNE %s: %s offset %.3f (was %.3f)", s.name, sol.isForward ? "forward" : "right",
                        sol.offset, current);
            screenPrint(6, "pose (%.1f, %.1f, %.0f) %s wall  read %.2f exp %.2f%s%s", x, y, headingDeg,
                        sol.hitsXWall ? "x" : "y", d, sol.expected, d > s.maxRange ? " PAST maxRange" : "",
                        steep ? " TOO ANGLED" : "");
        } else {
            screenPrint(5, "TUNE %s: no reading", s.name);
            screenPrint(6, "");
        }

        pros::delay(20);
    }

    std::printf("\n--- offsets from pose (%.2f, %.2f, %.1f): paste into the sensor table in "
                "robotConfig(), src/main.cpp ---\n", x, y, headingDeg);
    for (int i = 0; i < count; i++) {
        loc::DistanceSensorConfig& s = cfg.sensors[i];
        bool tuned = i < 16 && best[i].valid;
        if (tuned) (best[i].isForward ? s.forward : s.right) = best[i].offset;
        std::printf("  %-6s right %7.3f  forward %7.3f  angle %5.1f  %s\n", s.name, s.right, s.forward, s.angleDeg,
                    tuned ? (best[i].isForward ? "(forward tuned)" : "(right tuned)") : "(not tuned)");
    }
    screenPrint(5, "offset tuner done, table in terminal");
    screenPrint(6, "");
    controller.clear();
    tuningToolActive = false;
}
