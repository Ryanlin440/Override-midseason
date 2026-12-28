/*
 * localization/localizer.hpp
 *
 * Takes the raw sensor numbers, exactly as the robot's sensors give them, and turns them into
 * a position from the position tracker (UKF).
 *
 * What it does every loop:
 *   - lines up the IMU and tracking wheel readings in time (RobotConfig::imuLeadMs)
 *   - works out how the robot moved from the tracking wheels and IMU, and moves the guess,
 *     getting less sure the farther and harder the robot moved
 *   - checks each distance reading (no reading / error / sensor not sure / too close or far /
 *     not a fresh reading / spinning too fast), turns mm into inches, works out where the robot
 *     was when the reading was taken (a short moment ago), and nudges the guess with it
 *   - if the readings keep disagreeing with the guess, makes the tracker less sure of itself so
 *     the walls can pull it back
 *
 * Doesn't use any robot-only code, so it also runs on a laptop.
 */

#pragma once

#include <cstdint>

#include "localization/robot_config.hpp"
#include "localization/ukf.hpp"

namespace loc {

constexpr int kMaxSensors = kMaxChannels;
constexpr int kDistanceError = 2147483647; /* the number PROS gives back when a sensor has an error */
constexpr int kDistanceNothing = 9999;     /* what a distance sensor reads when it sees nothing */

/* All the raw sensor numbers for one loop. */
struct RawInputs {
    std::uint32_t timeMs = 0;       /* time since the program started, in ms */
    double verticalInches = 0;      /* total inches the forward wheel has rolled */
    double horizontalInches = 0;    /* total inches the sideways wheel has rolled, + = robot moved RIGHT (flipped from LemLib) */
    double imuRotationDeg = 0;      /* total degrees the IMU has turned, clockwise = + */
    int distanceMm[kMaxSensors] = {}; /* each distance sensor's reading in mm, in the same order as RobotConfig::sensors */
    int confidence[kMaxSensors] = {}; /* how sure each distance sensor says it is */
};

/* What happened to one distance sensor's reading this loop. */
enum class SensorStatus : unsigned char {
    Used,          /* went into the tracker */
    NoReading,     /* saw nothing, had an error, or read zero */
    LowConfidence, /* the sensor said it wasn't sure */
    OutOfRange,    /* closer than minRange or farther than the sensor's maxRange */
    Waiting,       /* same number as last loop, so not a fresh reading yet */
    Turning,       /* robot spinning faster than maxTurnRateDegPerS */
    Moving,        /* old way (useWhileMoving = false): robot hasn't stopped yet */
    Steep,         /* beam would hit the wall at too much of a slant */
    Gated,         /* too far from what the tracker expected (something in the way?) */
};

/* Gives back a short word for a sensor status, for logs and the screen. */
const char* statusName(SensorStatus s);

/* A summary of what happened during one loop, for logs and debugging. */
struct StepReport {
    SensorStatus status[kMaxSensors] = {};
    double reading[kMaxSensors] = {};   /* what each sensor read, in inches (-1 if nothing) */
    double predicted[kMaxSensors] = {}; /* what the tracker expected it to read */
    double nis[kMaxSensors] = {};       /* how surprising each reading was (about 1 is normal) */
    double ageMs[kMaxSensors] = {};     /* how old each reading was assumed to be */
    int used = 0;
    bool recovered = false; /* true if the "getting un-lost" step kicked in this loop */
    double turnRateDegPerS = 0; /* how fast the robot is turning (smoothed) */
    double speedInPerS = 0;     /* how fast it's driving, over the last 50 ms */
    double accelInPerS2 = 0;    /* how fast its speed is changing, over the last 100 ms */
    bool settled = false;       /* true if distance readings were allowed this loop */
    double corrX = 0, corrY = 0, corrHeadingDeg = 0; /* how much the distance sensors moved the position this loop */
};

/* Feeds raw sensor numbers into the position tracker every loop and keeps the history it needs. */
class Localizer {
  public:
    /* Sets up the tracker with the robot's measurements and tuning knobs. */
    Localizer(const RobotConfig& robot, const Tuning& tuning);

    /* Puts the robot at a new spot, LemLib style (inches, heading in degrees clockwise from +Y),
       with how unsure we are about it. */
    void reset(double x, double y, double headingDeg, double positionSigma = 0.5, double headingSigmaDeg = 1);

    /* Runs one loop of the tracker with this loop's sensor numbers. */
    void step(const RawInputs& in);

    /* Current x position, in inches (LemLib style). */
    double x() const { return ukf_.state()[0]; }
    /* Current y position, in inches (LemLib style). */
    double y() const { return ukf_.state()[1]; }
    /* Current heading in degrees, clockwise from +Y (LemLib style). */
    double headingDeg() const { return thetaToHeading(ukf_.state()[2]); }
    /* Position after this loop's wheel movement but BEFORE the distance sensors nudged it: x. */
    double predictedX() const { return predicted_[0]; }
    /* Same as above, for y. */
    double predictedY() const { return predicted_[1]; }
    /* Same as above, for heading. */
    double predictedHeadingDeg() const { return thetaToHeading(predicted_[2]); }

    /* Lets other code look at the filter inside. */
    const Ukf& filter() const { return ukf_; }
    /* What happened during the last loop. */
    const StepReport& report() const { return report_; }
    /* The robot measurements it was set up with. */
    const RobotConfig& robot() const { return robot_; }
    /* The tuning knobs it was set up with. */
    const Tuning& tuning() const { return tuning_; }
    /* Where sensor number i is on the robot. */
    const BodyMount& mount(int i) const { return mounts_[i]; }
    /* How many distance sensors it's using. */
    int sensorCount() const { return sensorCount_; }

  private:
    /* Copies the tuning knobs into the filter's settings. */
    static Ukf::Params filterParams(const RobotConfig& robot, const Tuning& tuning);

    struct RawSample { std::uint32_t t; double v, h, imu; };
    struct OdomSample { std::uint32_t t; double x, y, th; };
    static constexpr int kRawHist = 32;  /* remembers the last 320 ms of raw readings (at 10 ms a loop) */
    static constexpr int kOdomHist = 64; /* remembers the last 640 ms of wheel-only positions */

    /* Saves this loop's raw wheel and IMU numbers into the short history. */
    void pushRaw(const RawInputs& in);
    /* Looks up the raw wheel and IMU numbers at time t, blending between saved ones. */
    RawSample rawAt(double t) const;
    /* Looks up the wheel-only position at time t, blending between saved ones. */
    OdomSample odomAt(double t) const;
    /* Works out where the robot was at time t, compared to where it is now (Measurement::back). */
    void backAt(double t, double back[3]) const;

    RobotConfig robot_;
    Tuning tuning_;
    Ukf ukf_;
    BodyMount mounts_[kMaxSensors];
    int sensorCount_;

    bool havePrev_ = false;
    std::uint32_t prevMs_ = 0;
    RawSample prevAligned_ = {};
    RawSample raw_[kRawHist] = {};
    int rawCount_ = 0, rawNext_ = 0;
    OdomSample odom_[kOdomHist] = {};
    int odomCount_ = 0, odomNext_ = 0;
    double odomPose_[3] = {0, 0, 0}; /* position from the wheels alone, in its own made-up starting spot */
    double predicted_[3] = {0, 0, 0};

    int lastRawMm_[kMaxSensors] = {};
    std::uint32_t lastUsedMs_[kMaxSensors] = {};
    bool everUsed_[kMaxSensors] = {};
    /* for the "only use readings when stopped" check (old way) and the "spinning too fast" check */
    double turnEma_ = 0;
    bool slow_ = false;
    std::uint32_t slowSinceMs_ = 0;
    /* for the "getting un-lost" check */
    double nisEma_[kMaxSensors] = {};
    double signEma_[kMaxSensors] = {};
    std::uint32_t lastOfferMs_[kMaxSensors] = {};
    bool lostActive_ = false;
    std::uint32_t lostSinceMs_ = 0;
    StepReport report_;
};

} // namespace loc
