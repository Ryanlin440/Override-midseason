/*
 * localization/geometry.hpp
 *
 * Small math helpers for the position tracker: turning angles between degrees and radians,
 * switching between the two ways of measuring direction, and working out how far a distance
 * sensor should see to the wall from a given spot on the field.
 *
 * Two ways of measuring direction meet here:
 *   LemLib / PROS / Desmos: heading in degrees, 0 = facing +Y, going up clockwise.
 *                           Sensor positions are measured as +right and +forward from the robot's center.
 *   Inside the filter:      angle in radians, 0 = facing +X, going up counterclockwise.
 *                           Positions on the robot are measured as +forward and +left.
 * The field's x and y are the same in both. Only switch between them with the helpers in this file.
 */

#pragma once

#include <algorithm>
#include <cmath>

namespace loc {

constexpr double kPi = 3.14159265358979323846;

/* Turns degrees into radians (the angle unit the math functions use). */
inline double degToRad(double d) { return d * kPi / 180.0; }
/* Turns radians back into degrees. */
inline double radToDeg(double r) { return r * 180.0 / kPi; }

/* Keeps an angle between -180 and +180 degrees (in radians), so 370 degrees becomes 10 degrees. */
inline double normalizeAngle(double a) { return std::remainder(a, 2.0 * kPi); }

/* Turns a LemLib heading (degrees, clockwise from +Y) into the angle the filter uses
   (radians, counterclockwise from +X). */
inline double headingToTheta(double headingDeg) { return normalizeAngle(degToRad(90.0 - headingDeg)); }

/* Turns the filter's angle back into a LemLib heading between 0 and 360 degrees. */
inline double thetaToHeading(double theta) {
    double h = std::fmod(90.0 - radToDeg(theta), 360.0);
    return h < 0 ? h + 360.0 : h;
}

/* Where a distance sensor sits on the robot and which way it points, measured the way the
   filter likes: inches forward and left of center, plus a direction arrow one unit long. */
struct BodyMount {
    double forward, left;
    double dirX, dirY;
};

/* Takes a sensor position written the normal way (inches right, inches forward, and degrees
   clockwise from the front) and turns it into the filter's way of describing it. */
inline BodyMount mountFromRobotFrame(double right, double forward, double angleCwDeg) {
    double a = degToRad(-angleCwDeg);
    return {forward, -right, std::cos(a), std::sin(a)};
}

/* The answer to "where would this sensor's beam hit the wall?" */
struct RayHit {
    double distance;  /* inches from the front of the sensor to the wall */
    double incidence; /* how far off from hitting the wall straight on, in radians (0 = straight on) */
    bool hitsXWall;   /* true = hits the left or right wall, false = hits the top or bottom wall */
};

/* Works out what a distance sensor SHOULD read if the robot is at spot (x, y) facing angle theta,
   on a square field whose walls are "half" inches from the center in every direction.
   It follows the sensor's beam out until it hits a wall and gives back the distance, how
   slanted the hit is, and which wall it hit.
   Two details keep the tracker's math smooth:
     - if the guessed spot is outside the walls, the starting point is pulled back inside
     - the answer is NOT cut off at the sensor's max range (we only use a sensor when it actually
       got a reading, and cutting it off would hide how the reading changes as the robot moves) */
inline RayHit raycast(double x, double y, double theta, const BodyMount& m, double half) {
    double c = std::cos(theta), s = std::sin(theta);
    double ox = std::clamp(x + c * m.forward - s * m.left, -half, half);
    double oy = std::clamp(y + s * m.forward + c * m.left, -half, half);
    double dx = c * m.dirX - s * m.dirY;
    double dy = s * m.dirX + c * m.dirY;

    double tx = INFINITY, ty = INFINITY;
    if (std::fabs(dx) > 1e-12) tx = ((dx > 0 ? half : -half) - ox) / dx;
    if (std::fabs(dy) > 1e-12) ty = ((dy > 0 ? half : -half) - oy) / dy;

    bool hitsX = tx < ty;
    double t = hitsX ? tx : ty;
    if (!std::isfinite(t)) return {4 * half, 0, hitsX};
    double incidence = std::acos(std::min(1.0, std::fabs(hitsX ? dx : dy)));
    return {std::clamp(t, 0.0, 4 * half), incidence, hitsX};
}

} // namespace loc
