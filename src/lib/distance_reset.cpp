#include "robot.h"
#include "localization/robot_config.hpp"
#include <cmath>
#include <cstdio>

namespace {

/* The closest and farthest the V5 distance sensor can measure, in inches. */
constexpr double MAX_RANGE = 78.74;
constexpr double MIN_RANGE = 0.8;
/* If a sensor's beam hits the wall at a slant steeper than this many degrees, we ignore it.
   Slanted beams give bad readings. */
constexpr double MAX_INCIDENCE_DEG = 35.0;
/* The sensor rates how sure it is from 0 to 63. Readings rated below this get thrown out.
   The sensor only gives a real rating past 200 mm (about 8 inches); closer than that it always says 63. */
constexpr int MIN_CONFIDENCE = 30;

constexpr double DEG_TO_RAD = M_PI / 180.0;

/* Where one distance sensor sits on the robot and which way it points. */
struct SensorMount {
    pros::Distance* sensor;
    double offX;  /* how far right of the robot's center, in inches */
    double offY;  /* how far forward of the robot's center, in inches */
    double angle; /* which way it points, in degrees clockwise: front 0, right 90, back 180, left 270 */
    const char* name;
    double maxRange = MAX_RANGE; /* readings farther than this (inches) are ignored */
};

/* Where each sensor sits, how big the field is, and which sensor is which all come from
   robotConfig() in main.cpp. The position tracker (UKF) and offsetTuner() use the same list,
   so only change them there. */
constexpr int MAX_MOUNTS = 8;

/* The list of all distance sensors on the robot, plus half the field's width. */
struct MountTable {
    SensorMount mounts[MAX_MOUNTS];
    int count = 0;
    double fieldHalf = 0;
};

/* Builds the list of distance sensors from the robot's settings the first time it's asked,
   then hands back that same list every time after. Sensors that aren't plugged in are skipped. */
const MountTable& mountTable() {
    static const MountTable table = [] {
        MountTable t;
        loc::RobotConfig cfg = loc::robotConfig();
        t.fieldHalf = cfg.fieldHalf;
        for (const loc::DistanceSensorConfig& s : cfg.sensors) {
            pros::Distance* device = distanceSensorFor(s.name);
            if (!device || t.count == MAX_MOUNTS) continue;
            t.mounts[t.count++] = {device, s.right, s.forward, s.angleDeg, s.name, s.maxRange};
        }
        return t;
    }();
    return table;
}

/* Reads one distance sensor and gives back how far away the wall is, in inches.
   The sensor itself reports millimeters, so the checks are done in millimeters first.
   Gives back -1 if the reading can't be trusted (error, too close, too far, or the sensor isn't sure).
   It also hands back the raw millimeter reading and how sure the sensor was. */
double readInches(pros::Distance& sensor, int& mm, int& conf, double maxRange = MAX_RANGE) {
    mm = sensor.get();
    conf = sensor.get_confidence();
    if (mm == PROS_ERR || mm <= 0 || mm >= 9999) return -1;
    if (mm > 200 && conf < MIN_CONFIDENCE) return -1;
    double inches = mm / 25.4;
    if (inches < MIN_RANGE || inches > maxRange) return -1;
    return inches;
}

/* What one sensor's wall reading tells us about where the robot's center is,
   along one direction (left/right or up/down the field). */
struct WallReading {
    bool isX;      /* true if it hit a left or right wall, false if it hit a top or bottom wall */
    double solved; /* where that puts the robot's center along that direction, in inches */
    double d;      /* the sensor's reading, in inches */
    const char* name;
};

/* Checks every distance sensor and works out where each one says the robot's center is.
   Using where the robot thinks it is now, it figures out which wall each beam should hit and
   how far away that wall should be. It skips a sensor if the beam hits the wall at too steep a
   slant, if the robot's tracking says the sensor is past the wall, if the reading is bad, or if
   it's the one sensor we were told to leave out. For the rest, it works backward from the reading
   to where the robot's center must be. Gives back how many good readings it found.
   If log is on, it prints each sensor's details to the computer. */
int wallReadings(const lemlib::Pose& pose, WallReading out[MAX_MOUNTS], bool log = false,
                 const pros::Distance* skipSensor = nullptr) {
    const MountTable& table = mountTable();
    const double FIELD_HALF = table.fieldHalf;
    double t = pose.theta * DEG_TO_RAD;
    double sinT = std::sin(t);
    double cosT = std::cos(t);
    int count = 0;

    if (log) std::printf("pose (%.2f, %.2f, %.1f)\n", pose.x, pose.y, pose.theta);

    for (int i = 0; i < table.count; i++) {
        const SensorMount& m = table.mounts[i];
        if (m.sensor == skipSensor) continue;
        double dx = m.offX * cosT + m.offY * sinT;
        double dy = -m.offX * sinT + m.offY * cosT;
        double sx = pose.x + dx;
        double sy = pose.y + dy;

        double a = t + m.angle * DEG_TO_RAD;
        double dirX = std::sin(a);
        double dirY = std::cos(a);

        double tX = INFINITY, tY = INFINITY;
        if (dirX > 1e-9) tX = (FIELD_HALF - sx) / dirX;
        else if (dirX < -1e-9) tX = (-FIELD_HALF - sx) / dirX;
        if (dirY > 1e-9) tY = (FIELD_HALF - sy) / dirY;
        else if (dirY < -1e-9) tY = (-FIELD_HALF - sy) / dirY;

        bool hitsXWall = tX < tY;
        double expected = hitsXWall ? tX : tY;
        double incidence = std::acos(std::fabs(hitsXWall ? dirX : dirY)) / DEG_TO_RAD;

        int mm, conf;
        double d = readInches(*m.sensor, mm, conf, m.maxRange);

        const char* skip = nullptr;
        if (expected <= 0) skip = "odom says sensor is past the wall";
        else if (incidence > MAX_INCIDENCE_DEG) skip = "angle to wall too steep";
        else if (d < 0) skip = "no usable reading";

        if (log) {
            std::printf("  %-5s raw %4d mm  conf %2d  read %6.2f  expect %6.2f  wall %s  inc %4.1f",
                        m.name, mm, conf, mm / 25.4, expected, hitsXWall ? "x" : "y", incidence);
        }
        if (skip) {
            if (log) std::printf("  SKIP: %s\n", skip);
            continue;
        }

        double solved;
        if (hitsXWall) {
            double wall = dirX > 0 ? FIELD_HALF : -FIELD_HALF;
            solved = wall - d * dirX - dx;
        } else {
            double wall = dirY > 0 ? FIELD_HALF : -FIELD_HALF;
            solved = wall - d * dirY - dy;
        }
        if (log) std::printf("  -> %s = %.2f\n", hitsXWall ? "x" : "y", solved);
        out[count++] = {hitsXWall, solved, d, m.name};
    }
    return count;
}

/* Combines all the sensors' wall readings into one best guess of the robot's x and y.
   Closer readings count for more, since the sensor is more accurate up close.
   hasX / hasY say whether any sensor could see a wall in that direction at all. */
void wallEstimate(double& x, bool& hasX, double& y, bool& hasY, bool log = false,
                  const pros::Distance* skipSensor = nullptr) {
    WallReading readings[MAX_MOUNTS];
    int count = wallReadings(chassis.getPose(), readings, log, skipSensor);
    double xSum = 0, ySum = 0;
    double xWeight = 0, yWeight = 0;
    for (int i = 0; i < count; i++) {
        double weight = 1.0 / (readings[i].d * readings[i].d);
        if (readings[i].isX) xSum += readings[i].solved * weight, xWeight += weight;
        else ySum += readings[i].solved * weight, yWeight += weight;
    }

    hasX = xWeight > 0;
    hasY = yWeight > 0;
    x = hasX ? xSum / xWeight : 0;
    y = hasY ? ySum / yWeight : 0;
}

/* Settings for the background blending of wall readings into the robot's position.
   "Unsure" numbers below are in square inches (an unsure-ness of 0.25 means about 0.5 inches off). */

/* How much more unsure the tracking wheels get for every inch driven. 0.01 means about 1 inch
   of drift after driving 100 inches. */
constexpr double FUSE_Q_PER_INCH = 0.01;
/* How unsure the tracking wheels are right after a reset (0.25 = about half an inch), and the
   most unsure they're allowed to get, so it can't grow forever. */
constexpr double FUSE_P_RESET = 0.25;
constexpr double FUSE_P_MAX = 100.0;
/* How far off a distance sensor might be: the bigger of SENSOR_SIGMA_MIN inches or
   SENSOR_SIGMA_FRAC times the reading. From the V5 spec sheet: about 15 mm up close
   (under 200 mm), about 5% of the distance farther than that. */
constexpr double SENSOR_SIGMA_MIN = 0.6;
constexpr double SENSOR_SIGMA_FRAC = 0.05;
/* Ignore a reading if it disagrees with the tracking wheels by much more than we'd expect
   (this many times the usual amount). That usually means a robot or game piece is in the way. */
constexpr double FUSE_GATE_SIGMAS = 3.0;
/* Don't use the sensors while turning faster than this (degrees per second). The reading lags
   behind and the beam sweeps across the wall, so it can't be trusted. */
constexpr double FUSE_MAX_TURN_RATE = 60.0;
/* If the position jumps more than this many inches in one loop, someone set the position by hand,
   so treat it like a fresh reset. */
constexpr double FUSE_TELEPORT_IN = 5.0;
/* How often the background loop runs, in milliseconds. The sensors only update about every 33 ms,
   so running faster would just reuse the same reading. */
constexpr int FUSE_LOOP_MS = 35;

/* How unsure we are about the robot's x and y right now. Changed by the background blending
   loop and by distanceReset(). */
double fuseP[2] = {FUSE_P_RESET, FUSE_P_RESET};

} // namespace

bool poseFusionEnabled = true;

/* Snaps the robot's position to what the distance sensors see on the walls.
   If a heading is given, it sets that first. Then it takes a few sets of readings (35 ms apart),
   averages them, and replaces x and/or y (whichever you asked for and a sensor could see).
   One sensor can be left out. Gives back true if it changed anything, false if no sensor could help. */
bool distanceReset(double heading, bool resetX, bool resetY, int samples, const pros::Distance* skipSensor) {
    if (!std::isnan(heading)) {
        lemlib::Pose now = chassis.getPose();
        chassis.setPose(now.x, now.y, heading);
    }

    double xSum = 0, ySum = 0;
    int xCount = 0, yCount = 0;
    for (int i = 0; i < samples; i++) {
        if (i > 0) pros::delay(35);
        double x, y;
        bool hasX, hasY;
        wallEstimate(x, hasX, y, hasY, false, skipSensor);
        if (hasX) xSum += x, xCount++;
        if (hasY) ySum += y, yCount++;
    }

    bool fixX = resetX && xCount > 0;
    bool fixY = resetY && yCount > 0;
    if (!fixX && !fixY) return false;

    lemlib::Pose now = chassis.getPose();
    chassis.setPose(fixX ? xSum / xCount : now.x, fixY ? ySum / yCount : now.y, now.theta);
    if (fixX) fuseP[0] = FUSE_P_RESET;
    if (fixY) fuseP[1] = FUSE_P_RESET;
    return true;
}

/* Starts a loop that runs in the background for the whole match and keeps gently correcting
   the robot's position using the distance sensors.
   Each loop (about every 35 ms):
   - The farther the robot has driven, the less we trust the tracking wheels.
   - If it's not turning fast, each wall reading pulls the position toward what the sensor saw.
     The less we trust the wheels compared to the sensor, the harder it pulls. Readings that
     disagree way too much are ignored (something is probably blocking the sensor).
   - The correction is added on top of the newest position so no driving is lost, and it isn't
     counted as distance driven.
   It shows how hard each direction was pulled and how unsure it is on the brain screen, and prints
   details to the computer about every half second. Turn it off with poseFusionEnabled. */
void startPoseFusion() {
    pros::Task fusion([]() {
        lemlib::Pose last = chassis.getPose();
        int loops = 0;
        while (true) {
            pros::delay(FUSE_LOOP_MS);
            lemlib::Pose pose = chassis.getPose();
            bool log = loops++ % 15 == 0;

            double moved = std::hypot(pose.x - last.x, pose.y - last.y);
            for (double& p : fuseP) {
                if (moved > FUSE_TELEPORT_IN) p = FUSE_P_RESET;
                else p = std::fmin(p + FUSE_Q_PER_INCH * moved, FUSE_P_MAX);
            }
            last = pose;

            double gain[2] = {-1, -1};
            bool turningFast = std::fabs(imu.get_gyro_rate().z) > FUSE_MAX_TURN_RATE;
            if (poseFusionEnabled && !turningFast) {
                WallReading readings[MAX_MOUNTS];
                int count = wallReadings(pose, readings, log);

                double fused[2] = {pose.x, pose.y};
                for (int i = 0; i < count; i++) {
                    int axis = readings[i].isX ? 0 : 1;
                    double sigma = std::fmax(SENSOR_SIGMA_MIN, SENSOR_SIGMA_FRAC * readings[i].d);
                    double r = sigma * sigma;
                    double innovation = readings[i].solved - fused[axis];
                    if (std::fabs(innovation) > FUSE_GATE_SIGMAS * std::sqrt(fuseP[axis] + r)) {
                        if (log) std::printf("  %s: innov %.2f GATED\n", readings[i].name, innovation);
                        continue;
                    }
                    double k = fuseP[axis] / (fuseP[axis] + r);
                    fused[axis] += k * innovation;
                    fuseP[axis] *= 1 - k;
                    gain[axis] = k;
                    if (log) std::printf("  %s: innov %.2f  K %.3f\n", readings[i].name, innovation, k);
                }

                double nudgeX = fused[0] - pose.x;
                double nudgeY = fused[1] - pose.y;
                if (nudgeX != 0 || nudgeY != 0) {
                    lemlib::Pose now = chassis.getPose();
                    chassis.setPose(now.x + nudgeX, now.y + nudgeY, now.theta);
                    last.x += nudgeX;
                    last.y += nudgeY;
                }
            }

            char kx[8] = "--", ky[8] = "--";
            if (gain[0] >= 0) std::snprintf(kx, sizeof(kx), "%.2f", gain[0]);
            if (gain[1] >= 0) std::snprintf(ky, sizeof(ky), "%.2f", gain[1]);
            screenPrint(SCREEN_LOCALIZATION, "Kx %s Ky %s  sx %.2f sy %.2f%s", kx, ky, std::sqrt(fuseP[0]),
                        std::sqrt(fuseP[1]), turningFast ? " TURN" : "");
        }
    });
}

/* Starts a loop in the background that keeps showing where the distance sensors think the robot
   is (x and y) on the brain screen, about 20 times a second. It doesn't move the robot.
   About every half second it also prints each sensor's details to the computer. Handy for testing. */
void startWallEstimatePrinter() {
    pros::Task printer([]() {
        int loops = 0;
        while (true) {
            double x, y;
            bool hasX, hasY;
            wallEstimate(x, hasX, y, hasY, loops % 10 == 0);
            loops++;

            char xText[12] = "--", yText[12] = "--";
            if (hasX) std::snprintf(xText, sizeof(xText), "%.2f", x);
            if (hasY) std::snprintf(yText, sizeof(yText), "%.2f", y);
            screenPrint(SCREEN_LOCALIZATION, "Wall X: %s  Y: %s", xText, yText);
            pros::delay(50);
        }
    });
}
