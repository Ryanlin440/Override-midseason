/*
 * localization/ukf.hpp
 *
 * The filter that combines sensors to figure out where the robot is (UKF).
 * It keeps a best guess of the robot's x, y (inches) and facing angle, plus how unsure it is.
 * Every loop it moves the guess using the tracking wheels and IMU, then checks the guess against
 * what the distance sensors see on the walls and nudges it.
 * It can also try to learn whether each tracking wheel reads a little long or short
 * (a wheel that reads 1% long has a size error of +0.01).
 *
 * Based on simulation/ukf.py in github.com/Ryanlin440/ukfwithpython, with these changes:
 *   - each move is treated as a smooth curve instead of a straight line, which is more accurate
 *     during fast turns
 *   - single readings can be skipped (too surprising, or the beam hits the wall at too steep an angle)
 *   - a reading can be checked against where the robot WAS when it was taken (Measurement::back),
 *     so distance sensors work while driving even though their readings arrive a little late
 *   - surprise is judged differently for short and long readings: an object in the way can only
 *     make a reading short
 *
 * Uses only fixed-size lists, so it never asks for extra memory while running. Doesn't use any
 * robot-only code, so it also runs on a laptop.
 */

#pragma once

#include "localization/geometry.hpp"

namespace loc {

constexpr int kMaxChannels = 8; /* most distance sensors the filter can handle */
constexpr int kMaxState = 5;    /* most numbers it keeps track of: x, y, angle, and the two wheel size errors */
constexpr int kMaxSigma = 2 * kMaxState + 1; /* most test guesses it ever uses at once */

/* One distance reading handed to the filter. */
struct Measurement {
    int mount;    /* which sensor this is (its spot in the list given to setMounts()) */
    double range; /* what it read, in inches */
    double sigma; /* how much we expect it to be off by, in inches */
    /* Where the robot was when the reading was taken, compared to where it is now: inches forward,
       inches left, and how much it has turned (radians, counterclockwise). All 0 = taken right now. */
    double back[3] = {0, 0, 0};
};

/* What happened to a reading: used, thrown out for being too surprising, or skipped for being too slanted. */
enum class Verdict : unsigned char { Used, Gated, Steep };

/* A summary of what the filter did with one batch of distance readings. */
struct UpdateStats {
    int offered = 0, used = 0, gated = 0, steep = 0;
    Verdict verdict[kMaxChannels] = {};
    double predicted[kMaxChannels] = {};  /* what the filter expected each sensor to read */
    double nis[kMaxChannels] = {};        /* how surprising each reading was (about 1 is normal) */
    double innovation[kMaxChannels] = {}; /* reading minus expected (+ = longer than expected) */
};

/* How the tracking wheels and IMU moved during one loop, plus how much to trust that move. */
struct OdomStep {
    double vertical = 0;          /* inches the forward wheel rolled (+ forward) */
    double horizontal = 0;        /* inches the sideways wheel rolled (+ left) */
    double dTheta = 0;            /* how much the robot turned, from the IMU (radians, counterclockwise) */
    double verticalRight = 0;     /* how far the wheels are from the robot's center, in inches */
    double horizontalForward = 0;
    /* how much this move might be off: forward, sideways, and turning */
    double sigmaForward = 0, sigmaLateral = 0, sigmaTheta = 0;
    double scaleVar = 0; /* how much the wheel size guesses are allowed to change this loop */
};

/* The filter itself: keeps the best guess of where the robot is and how unsure it is. */
class Ukf {
  public:
    /* Settings for the filter. Filled in from the tuning knobs in robot_config.hpp. */
    struct Params {
        double alpha = 1, beta = 2, kappa = 0; /* how spread out the test guesses are */
        double fieldHalf = 72;
        double positionBound = 65;    /* x and y are never allowed past this (the robot can't be inside a wall) */
        double gateSigmas = 3;        /* how surprising a SHORT reading can be before it's thrown out; 0 or less = never */
        double gateLongSigmas = 6;    /* same for LONG readings; 0 or less = never */
        double maxIncidenceRad = kPi; /* skip beams more slanted than this; 90 degrees or more = never skip */
        /* The V5 sensor's beam is a cone, so a beam hitting the wall at an angle sees the cone's
           nearest edge and reads short. This is half the cone's width. 0 = treat it as a thin line. */
        double beamHalfAngleRad = 0;
        /* How much less to trust a reading the more slanted its beam is to the wall. 0 = don't care. */
        double angleSigmaGain = 0;
        /* Learning wheel size errors */
        bool estimateScale = false;
        double scaleSigma = 0.02;
        double scaleBound = 0.08;
    };

    /* Sets up the filter with its settings. */
    explicit Ukf(const Params& params);

    /* How many numbers the filter is keeping track of (3 normally, 5 if learning wheel sizes). */
    int dim() const { return n_; }

    /* Tells the filter where each distance sensor is on the robot. */
    void setMounts(const BodyMount* mounts, int count);
    /* Puts the robot at a new spot with a given amount of doubt. Keeps the wheel size guesses,
       since those belong to the robot, not to where it is. */
    void reset(double x, double y, double theta, const double P[3][3]);
    /* Forgets the wheel size guesses and starts them over. */
    void resetScale();

    /* Moves the guess forward using one loop of tracking wheel and IMU movement. */
    void predict(const OdomStep& step);

    /* Checks the guess against distance readings and nudges it. Bad readings are left out. */
    UpdateStats update(const Measurement* z, int count);

    /* Makes the filter less sure of its position. Used when it decides it's lost. */
    void inflate(double positionFactor, double headingFactor);
    /* Stops the filter from getting more sure of x and y than "sigma" inches. */
    void floorPosition(double sigma);

    /* The current best guess: x, y, angle (and wheel size errors if turned on). */
    const double* state() const { return x_; }
    /* How unsure the filter is about each number in its guess. */
    const double (&covariance() const)[kMaxState][kMaxState] { return P_; }
    /* The forward wheel's learned size error (0 if not learning). */
    double scaleVertical() const { return n_ > 3 ? x_[3] : 0; }
    /* The sideways wheel's learned size error (0 if not learning). */
    double scaleHorizontal() const { return n_ > 4 ? x_[4] : 0; }

    /* What one sensor should read if the robot were at "pose", and which wall it would hit. */
    RayHit expected(const double pose[3], int mount) const;
    /* Same, but for a reading taken a moment ago, at the spot described by "back". */
    RayHit expectedFrom(const double pose[3], const double back[3], int mount) const;

  private:
    /* Keeps the guess inside the field and the wheel size guesses within limits. */
    void clampState();
    /* Makes a handful of test guesses spread around the current guess. */
    void sigmaPoints(double out[kMaxSigma][kMaxState]) const;

    Params p_;
    int n_, ns_;
    double lambda_;
    double wm_[kMaxSigma], wc_[kMaxSigma];
    double x_[kMaxState] = {};
    double P_[kMaxState][kMaxState] = {};
    BodyMount mounts_[kMaxChannels] = {};
    int mountCount_ = 0;
};

/* Takes the robot's current spot and a "back" offset (inches forward, inches left, and turn,
   measured from the robot's point of view) and works out where on the field that earlier spot was. */
inline void composeBack(const double pose[3], const double back[3], double out[3]) {
    double c = std::cos(pose[2]), s = std::sin(pose[2]);
    out[0] = pose[0] + c * back[0] - s * back[1];
    out[1] = pose[1] + s * back[0] + c * back[1];
    out[2] = normalizeAngle(pose[2] + back[2]);
}

} // namespace loc
