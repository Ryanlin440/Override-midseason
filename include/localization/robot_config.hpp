/**
 * \file localization/robot_config.hpp
 *
 * EVERYTHING ABOUT THE ROBOT'S HARDWARE THAT THE UKF NEEDS LIVES HERE.
 * When the robot is rebuilt, edit littleX() at the bottom of this file and nothing else.
 * The UKF, distanceReset() (distance_reset.cpp) and offsetTuner() all read the sensor positions
 * and field size from here. Which pros::Distance each sensor name is: distanceSensorFor() in main.cpp.
 *
 * Robot frame used in this file (same as distance_reset.cpp and LemLib):
 *   positions are inches from the tracking center (the point LemLib tracks, normally the
 *   center of rotation): +right, +forward.
 *   angles are degrees clockwise from robot forward: front 0, right 90, back 180, left 270.
 *
 * Plain C++, no PROS headers, so it compiles on the laptop too.
 */

#pragma once

#include <vector>

namespace loc {

struct DistanceSensorConfig {
    const char* name;
    double right;    // position of the sensor's FACE, inches right of center (negative = left)
    double forward;  // inches forward of center (negative = behind)
    double angleDeg; // which way it points, clockwise from robot forward
    double maxRange = 78.74; // readings past this are dropped (V5 max is 2000 mm = 78.74 in)
};

struct OdomConfig {
    // Same numbers as the lemlib::TrackingWheel offsets in main.cpp. On the robot, ukf_task.cpp
    // reads them straight from LemLib, so main.cpp is where to change them.
    double verticalWheelRight = 0;     // vertical (forward-rolling) wheel, inches right of center
    double horizontalWheelForward = 0; // horizontal (sideways-rolling) wheel, inches forward of center
    // The wheels must count the way LemLib wants: vertical up when pushed forward, horizontal up
    // when pushed LEFT. If LemLib's own odometry is right, they are. ukf_task.cpp flips the
    // horizontal one before it reaches the filter, which works in up = right.
};

struct RobotConfig {
    double fieldHalf = 140.5 / 2; // inner wall to wall, divided by 2
    // Outside size of the robot. Only used to keep the estimate from going into a wall.
    double robotWidth = 11.5;
    double robotLength = 15.25;

    std::vector<DistanceSensorConfig> sensors;
    OdomConfig odom;

    int loopMs = 10; // localization task period
};

/// Filter tuning. These are starting guesses; Phase 5 fits them from robot logs.
struct Tuning {
    // Odometry error grows with how far the robot moves, not with time, and its VARIANCE (not its
    // sigma) is proportional to the distance. That way it doesn't depend on the loop period.
    // Same idea as FUSE_Q_PER_INCH in distance_reset.cpp.
    // Push test gave 0.005 (1 in off after 192 in); a real auto drifts a bit more. 0.01 = ~1 in
    // after 100 in. (0.02 and wheelVarPerRad = 4 were tuned while a rubber band was caught in a
    // tracking wheel; with the wheel fixed, odom matches the walls to ~0.5 in at stops.)
    double wheelVarPerInch = 0.01;   // in^2 per inch rolled
    // Extra position error per radian turned, if the tracking wheels skid on fast spins. 0 = none.
    double wheelVarPerRad = 0;
    double wheelFloorSigma = 0.0005; // inches per step, so a parked robot still has a little noise
    // The filter never gets more sure of x/y than this. Without it, a parked or slow robot gets so
    // confident that a new error (a bump, wheel slip) takes many seconds to correct.
    // Bigger = distance sensors correct faster but the pose jitters more. 0 = off.
    double minPositionSigma = 0.2;   // inches (0.3 corrected in ~0.7 s but trusted odom too little)
    // IMU heading error. The IMU drives heading in the prediction step and is NOT also used as a
    // measurement (it would be counting the same sensor twice).
    double imuVarPerRad = 3e-5;        // rad^2 per radian turned: about 2 deg sigma after 10 full turns
    double imuDriftDegPerSqrtS = 0.05; // random-walk drift while sitting still

    // Distance sensors. sigma = max(distSigmaMin, distSigmaFrac * reading). Smaller = trusted more.
    // History: 0.4 / 3% and 0.5 / 4% both trusted them too much; back to the V5 spec.
    double distSigmaMin = 0.6;   // inches
    double distSigmaFrac = 0.05;
    double minRange = 0.8;       // inches; closer than this the sensor isn't trustworthy
    int minConfidence = 30;      // 0-63; PROS only reports it past 200 mm
    int sensorPeriodMs = 33;     // V5 distance sensors update about every 33 ms; don't reuse a reading
    double sensorLatencyMs = 0;  // extra delay inside the sensor beyond the 33 ms refresh (fit from logs)
    bool lagCorrection = true;   // shift each reading to "now" using how fast it was changing
    // The beam is a cone, so it reads short when it hits a wall at an angle. Beams more than
    // maxIncidenceDeg from straight on are skipped (same as MAX_INCIDENCE_DEG in distance_reset.cpp).
    // Once the cone is measured (readings at known angles to a wall), beamHalfAngleDeg can model
    // the short reads instead. 0 = off.
    double maxIncidenceDeg = 35;
    double beamHalfAngleDeg = 0;
    // Below maxIncidenceDeg, trust a reading less the further the beam is from square to the wall
    // (robot heading away from 0/90/180/270). Sensor sigma is multiplied by:
    //   1 + angleSigmaGain * (1/cos(angle) - 1)
    // With 5: 0 deg x1.0, 10 deg x1.08, 20 deg x1.32, 30 deg x1.77, 35 deg x2.1. 0 = off.
    double angleSigmaGain = 5;
    // Speed gate: distance readings are only used once the robot has nearly stopped. Readings
    // taken while moving are stale (33 ms refresh + sensor lag) and the beam sweeps the wall, so
    // odometry alone handles the moves and the sensors correct at the end of each one.
    // 10 in/s is ~15% of top speed; a reading ~50 ms old is then ~0.5 in behind, under the sensor's
    // own noise at most ranges. (5 in/s / 15 deg/s / 100 ms barely ever opened in fast autos.)
    double maxSpeedInPerS = 10;     // skip readings while driving faster than this
    double maxTurnRateDegPerS = 30; // or turning faster than this
    int settleMs = 60;              // and wait this long after slowing down, so lagged readings clear

    // Outlier handling: a reading this many sigmas from what the filter expects is skipped
    // (another robot or a game element in the way). If lostMinSensors sensors all get skipped for
    // lostMs straight, the filter assumes it is the one that's wrong and widens its uncertainty.
    double gateSigmas = 3;
    int lostMs = 1000;      // ms the sensors must keep disagreeing before the filter gives in
    int lostMinSensors = 2; // how many must disagree at once before the filter gives in. With a
                            // healthy odom, one sensor disagreeing is usually an object in the way.
    double lostPositionInflation = 25; // position variance multiplier
    double lostHeadingInflation = 1;   // 1 = leave heading alone; the IMU is better at it than three beams

    // Unscented transform spread. Leave these alone.
    double alpha = 1, beta = 2, kappa = 0;
};

/// The current robot. EDIT THIS when the hardware changes.
inline RobotConfig littleX() {
    RobotConfig c;
    c.fieldHalf = 140.5 / 2;
    c.robotWidth = 11.5;  // TODO measure the rebuilt robot
    c.robotLength = 15.25;

    //            name     right   forward  angle  maxRange
    c.sensors = {
        // All capped at 36 in: past that, autos showed the beams hitting goals/stacks instead of the
        // wall (front sensor through the stack it's driving to). Close walls only, where readings
        // are also most accurate. Physical limits if you ever raise them: right fine to 69 in,
        // left bad past ~50 in.
        {"front",  -3.75,    .4+1.25,     0,   36},
        {"right",  3.55,   -.5,   90,    36},
        {"left",  -3.15-.46,   -.5,   270,   36},
    };

    c.odom.verticalWheelRight = -0.55;   // vertical_tracking_wheel in main.cpp
    c.odom.horizontalWheelForward = -1.5; // horizontal_tracking_wheel in main.cpp

    c.loopMs = 10;
    return c;
}

} // namespace loc
