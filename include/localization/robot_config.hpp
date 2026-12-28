/*
 * localization/robot_config.hpp
 *
 * The list of settings the position tracker needs, and its tuning knobs.
 * The robot's actual measurements (where each sensor sits, field size, tracking wheels, sensor
 * delay) are NOT here. They live in main.cpp, in robotConfig(), next to the sensors they describe.
 * Change main.cpp when the robot is rebuilt.
 *
 * How sensor positions are measured (same as distance_reset.cpp and LemLib):
 *   positions are inches from the robot's tracking center (the point LemLib follows, usually the
 *   point the robot spins around): + means to the right, + means forward.
 *   angles are degrees clockwise from the robot's front: front 0, right 90, back 180, left 270.
 *
 * This file doesn't use any robot-only code, so it also works on a laptop (tools/ukf_tool.cpp).
 */

#pragma once

#include <vector>

namespace loc {

/* Where one distance sensor is on the robot and which way it points. */
struct DistanceSensorConfig {
    const char* name;
    double right;    /* how far right of center the FRONT of the sensor is, in inches (negative = left) */
    double forward;  /* how far forward of center, in inches (negative = behind) */
    double angleDeg; /* which way it points, in degrees clockwise from the robot's front */
    double maxRange = 78.74; /* readings farther than this are thrown out (the V5 sensor tops out at 2000 mm = 78.74 in) */
};

/* Where the tracking wheels are on the robot. These are copied from the LemLib tracking wheel
   setup in main.cpp, so the numbers only have to be typed once.
   The wheels must count the way LemLib expects: the forward wheel counts up when pushed forward,
   the sideways wheel counts up when pushed LEFT. If LemLib's own position tracking is right, they
   already do. ukf_task.cpp flips the sideways wheel before handing it to the filter, which wants
   "up = right". */
struct OdomConfig {
    double verticalWheelRight = 0;     /* forward-rolling wheel: how far right of center, in inches */
    double horizontalWheelForward = 0; /* sideways-rolling wheel: how far forward of center, in inches */
};

/* All the physical facts about the robot and field the position tracker needs. */
struct RobotConfig {
    double fieldHalf = 140.5 / 2; /* half the field width, measured inside wall to inside wall */
    /* Outside size of the robot. Only used to stop the tracker from guessing the robot is inside a wall. */
    double robotWidth = 11.5;
    double robotLength = 15.25;

    std::vector<DistanceSensorConfig> sensors;
    OdomConfig odom;

    /* Timing, measured on this robot (tools/ukf_tool can work both out from a test recording). */
    /* How old a distance reading already is when we first see it, in ms. This covers the time
       the sensor spends measuring, processing, and sending the number to the brain. */
    double sensorLatencyMs = 25;
    /* How many ms the IMU's readings are ahead of the tracking wheels'. Positive = IMU is ahead,
       so the IMU is held back this much; negative holds the wheels back instead. With the sideways
       wheel 6.75 in off center, a few ms of mismatch is about 0.5 in of error per fast turn. */
    double imuLeadMs = 0;

    int loopMs = 10; /* how often the position tracker runs, in ms */
};

/* Gives back the robot's settings. Written in main.cpp so every hardware number is in one place. */
RobotConfig robotConfig();

/* The tuning knobs for the position tracker. These are starting values; tools/ukf_tool can replay
   a recording from the SD card to check them and suggest better ones. */
struct Tuning {
    /* ---- How much we trust the tracking wheels
       Tracking wheel error grows with how far the robot moves, not with how much time passes,
       so these are "per inch". */
    /* How much doubt to add per inch the wheels roll. Bigger = trust the wheels less.
       A push test gave 0.005 (1 in off after 192 in); real autons drift a bit more.
       0.01 means about 1 in of error after 100 in. */
    double wheelVarPerInch = 0.01;
    /* Extra doubt per inch while speeding up or braking hard. Tracking wheels bounce, lift and
       skid when the robot lurches. 2e-4 makes a hard lurch count 5x as much as cruising. */
    double wheelVarPerInchPerAccel = 2e-4;
    /* Extra doubt for every bit the robot turns, in case the tracking wheels skid on fast spins. 0 = none. */
    double wheelVarPerRad = 0.02;
    double wheelFloorSigma = 0.0005; /* a tiny bit of doubt every loop even when parked, in inches */
    /* The tracker is never allowed to be more sure of its x/y than this many inches. Without it,
       a parked or slow robot gets so sure of itself that a new mistake (a bump, a wheel slip)
       takes many seconds to fix. 0 = off. */
    double minPositionSigma = 0.2;
    /* How much we trust the IMU's heading. The IMU drives the heading directly; it is NOT also
       used as a separate check, since that would count the same sensor twice. */
    double imuVarPerRad = 3e-5;        /* doubt added per amount turned: about 2 degrees off after 10 full spins */
    double imuDriftDegPerSqrtS = 0.05; /* how much the IMU slowly drifts while sitting still */

    /* ---- Learning wheel size errors
       The tracker can try to figure out if a tracking wheel reads a little long or short by
       comparing it to the walls. OFF by default: in testing, wheel slip while speeding up looked
       like a size error, and the guesses came out wrong more often than they helped.
       If a wheel reads long at every speed, fix TRACKING_WHEEL_DIAMETER instead
       (ukf_tool fit measures it). */
    bool estimateWheelScale = false;
    double wheelScaleSigma = 0.02;         /* how unsure it starts about each wheel's size: +-2% */
    double wheelScaleVarPerInch = 1e-8;    /* lets the guess change slowly over time (tiles, wheel wear) */
    double wheelScaleBound = 0.08;         /* never believe a wheel is off by more than 8% */

    /* ---- How much we trust the distance sensors
       The expected error is the bigger of distSigmaMin or distSigmaFrac times the reading.
       Smaller numbers = trust the sensors more. */
    double distSigmaMin = 0.6;   /* smallest expected error, in inches */
    double distSigmaFrac = 0.05; /* expected error as a fraction of the reading (0.05 = 5%) */
    double minRange = 0.8;       /* inches; closer than this the sensor can't be trusted */
    int minConfidence = 30;      /* 0-63; the sensor only reports how sure it is past 200 mm */
    /* Each reading is used once, when its number changes (a fresh reading). A parked robot's
       reading may never change, so it gets used again after this many ms. */
    int reuseMs = 100;
    /* How well we know sensorLatencyMs, in ms. The faster the reading is changing, the less we
       trust it, because a small timing mistake turns into a bigger distance mistake. */
    double latencySigmaMs = 8;
    /* The sensor's beam is a cone (about +-12 degrees), so it reads short when it hits a wall at
       an angle: about 9% short at 30 degrees. Beams more than maxIncidenceDeg away from hitting
       straight on are skipped. Since readings are used while driving (often at slanted headings)
       this matters more: in testing, 20 worked better than 35 (35 let short readings pull the
       position up to 12 in off).
       beamHalfAngleDeg tries to correct for the short readings instead of skipping them. It
       didn't help in testing because the real cone's shape is unknown. 0 = off. */
    double maxIncidenceDeg = 20;
    double beamHalfAngleDeg = 0;
    /* Below maxIncidenceDeg, trust a reading less the more slanted the beam is to the wall.
       Bigger = trust slanted readings less. With 5: straight on counts fully, 10 degrees is
       trusted a little less (x1.08 error), 20 degrees x1.32, 30 degrees x1.77, 35 degrees x2.1. 0 = off. */
    double angleSigmaGain = 5;

    /* ---- When distance readings are used */
    /* true: readings are used while driving, matched up with where the robot was when the
       reading was taken.
       false: the old way, only once the robot has nearly stopped (slower than the two limits
       below, for settleMs). */
    bool useWhileMoving = true;
    double maxSpeedInPerS = 10;      /* old way only: "nearly stopped" speed, inches per second */
    int settleMs = 60;               /* old way only: how long it has to stay that slow, in ms */
    /* Both ways: skip readings while spinning faster than this (degrees per second). The beam
       sweeps along the wall so fast that a few ms of timing error becomes inches of distance. */
    double maxTurnRateDegPerS = 250;

    /* ---- Ignoring bad readings. A robot or game piece in front of a sensor can only make it read SHORT. */
    double gateSigmas = 3;       /* throw out a reading this much shorter than expected (bigger = more forgiving) */
    double gateLongSigmas = 6;   /* or this much longer (nothing in the way can cause that, so it's more forgiving) */

    /* ---- Getting un-lost. If the sensors keep disagreeing with the tracker, the tracker is
       probably the one that's wrong, so it becomes less sure of itself and lets the walls pull
       it back. Each sensor keeps a running score of how surprising its readings are
       (about 1 is normal). */
    double lostNis = 9;          /* a sensor whose score stays above this is "disagreeing" */
    int lostMs = 150;            /* how long (ms) it must keep disagreeing */
    int lostMinSensors = 2;      /* this many sensors disagreeing at once = lost... */
    bool lostOnLongReads = true; /* ...or one sensor that keeps reading LONG (an object can't cause that) */
    double lostPositionInflation = 9;  /* how much less sure it becomes about x/y when lost (9 = 3x the error) */
    double lostHeadingInflation = 1;   /* 1 = leave heading alone; the IMU is better at it */

    /* How spread out the tracker's test guesses are. Leave these alone. */
    double alpha = 1, beta = 2, kappa = 0;
};

} // namespace loc
