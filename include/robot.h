/**
 * \file robot.h
 *
 * Shared handles for every device and subsystem on the robot, plus the entry
 * point into the autonomous routes.
 *
 * The objects themselves are DEFINED once in src/main.cpp. This header only
 * declares them so other translation units (src/autons.cpp, etc.) can use them.
 *
 * Routes live in src/autons.cpp and are selected inside runAuton(), so adding
 * a new one never requires touching this header.
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <mutex>

#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

extern pros::MotorGroup left_motors;
extern pros::MotorGroup right_motors;
extern lemlib::Drivetrain drivetrain;
extern lemlib::Chassis chassis;

extern pros::Distance frontSensor;
extern pros::Distance leftSensor;
extern pros::Distance rightSensor;
extern pros::Distance clawSensor;
/// The pros::Distance for a sensor name in include/localization/robot_config.hpp, or nullptr.
pros::Distance* distanceSensorFor(const char* name);


// The V5 IMU under-reads turns slightly, and by a different amount each way.
// This scales its rotation so LemLib's odom (which reads the IMU through a
// pros::Imu*) gets true degrees. Each change in rotation is scaled by its own
// direction and added to a running total. Measured with spinTest() at full
// speed: 10 turns left read ~3588, right ~3581 instead of 3600.
class ScaledImu : public pros::Imu {
  public:
    ScaledImu(std::uint8_t port, double leftScale, double rightScale)
        : pros::Imu(port), leftScale(leftScale), rightScale(rightScale) {}
    double get_rotation() const override {
        double raw = pros::Imu::get_rotation();
        if (!std::isfinite(raw)) return raw; // still calibrating / error
        std::lock_guard<pros::Mutex> lock(mutex);
        double delta = raw - lastRaw;
        // positive = clockwise = right turn
        scaled += delta * (delta > 0 ? rightScale : leftScale);
        lastRaw = raw;
        return scaled;
    }
    double get_heading() const override {
        double heading = std::fmod(get_rotation(), 360.0);
        return heading < 0 ? heading + 360.0 : heading;
    }
    // these jump the raw rotation, so the running total has to follow
    std::int32_t reset(bool blocking = false) const override {
        std::int32_t result = pros::Imu::reset(blocking);
        zero();
        return result;
    }
    std::int32_t tare_rotation() const override {
        std::int32_t result = pros::Imu::tare_rotation();
        zero();
        return result;
    }
  private:
    void zero() const {
        std::lock_guard<pros::Mutex> lock(mutex);
        lastRaw = 0;
        scaled = 0;
    }
    double leftScale;
    double rightScale;
    mutable pros::Mutex mutex;
    mutable double lastRaw = 0;
    mutable double scaled = 0;
};
extern ScaledImu imu;
extern pros::Rotation vertical_rotation_sensor;
extern pros::Rotation horizontal_rotation_sensor;
extern lemlib::TrackingWheel vertical_tracking_wheel;
extern lemlib::TrackingWheel horizontal_tracking_wheel;
extern lemlib::OdomSensors sensors;

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern lemlib::ExpoDriveCurve throttle_curve;
extern lemlib::ExpoDriveCurve steer_curve;

extern pros::MotorGroup cascade;
extern pros::Rotation cascade_sensor;
extern lemlib::PID cascade_pid;
//void moveCascadeTo(double target);
/// Moves the cascade to `target` inches. By default it runs in its own task and returns right away,
/// so drive motions can run at the same time. Pass async = false to block until it's done.
/// A newer cascade command (another moveCascadeTo, openClaw, homing) cancels an older one.
void moveCascadeTo(double target, int timeoutMs = 2000, bool async = true);
/// Blocks until every moveCascadeTo() still running has finished (reached target or timed out).
void waitForCascade();
/// Stops any moveCascadeTo() still running (like a background lift). Call before driving the cascade by hand.
void stopCascadeMove();
/// Keeping the cascade down against the rubber bands: below this height the cascade is pushed down
/// gently instead of held, so the bands can't pop it up. Above it, it holds as before.
constexpr float CASCADE_HOLD_DOWN_ZONE_IN = 1.f;
/// Power (out of 127) for that push. Raise it if the bands still lift it, lower it if the motors get hot.
constexpr int CASCADE_HOLD_DOWN_POWER = 10;
/// Stops the cascade: pushes it down at the bottom (see above), holds it anywhere else.
void cascadeIdle();
/// How far (inches) the cascade lifts after grabbing. Used by L1Button() and closeClaw().
constexpr double GRAB_LIFT_IN = 3;

constexpr float HS_AXLE_DIAMETER = 0.8f; 
constexpr float CASCADE_TRAVEL_SCALE = 2.906f; // was 2.355; x1.234 from measured heights (7.8->9, 15.13->19.5, 18.57->22.5)
constexpr float INCHES_PER_DEGREE = (HS_AXLE_DIAMETER * 3.14159f) / 360.0f * CASCADE_TRAVEL_SCALE;
/// Height (inches) getCascadeInches() reads at the hard stop after homeCascade(). 0 = the hard stop
/// is the bottom, like the old zero was. Change it only if 0 should be somewhere else.
constexpr float CASCADE_HARDSTOP_IN = 0.0f;
/// Drives the cascade down until it stalls on the hard stop, then zeroes the sensor there, because
/// the rubber bands make the power-on position different every time. Blocks until done.
/// Does nothing if it's already been homed this power cycle.
void homeCascade(int timeoutMs = 1500);
/// Same, but in the background so the drive can start right away. moveCascadeTo() and openClaw()
/// wait for it to finish before they move the cascade. Does nothing if already homed or homing.
void homeCascadeAsync(int timeoutMs = 1500);
/// True once homeCascade() has zeroed the sensor this power cycle.
extern bool cascadeHomed;

float getCascadeInches();
/// Power for driving the cascade down (main.cpp). Used by L1Button() and openClaw().
float cascadeDownSpeed();

extern pros::adi::DigitalOut claw;
extern bool clawBool;
extern pros::adi::DigitalOut toucher;
extern pros::adi::DigitalOut wedge;


// Toggle intake: motor + optical sensor that sorts by alliance color (isRed).
extern pros::Motor toggleMotor;
extern pros::Optical toggleSensor;
/// Starts the always-on toggle task (called from initialize()). While autoToggleEnabled is true it
/// spins toggleMotor at a fixed speed until OUR color is seen, then stops and holds. Gives up on an
/// object after 5 s. Nothing in front = off.
void startAutoToggle();
/// Set false before driving toggleMotor yourself (driver button, auton), true to hand it back.
extern bool autoToggleEnabled;
/// True when something is in front of toggleSensor and it is showing our alliance color (isRed).
bool toggleSeesOurs();
/// Speed (rpm) the toggle spins at while looking for our color.
int toggleSearchRpm();
/// Degrees the toggle coasted after seeing our color (overshoot) - debug readout.
extern double toggleLastTravel;


// ---------------------------------------------------------------- controller
extern pros::Controller controller;

// ------------------------------------- autonomous (autons.cpp, auton_selector.cpp)
/// Runs the route picked with autonSelector(). Routes are in src/autons.cpp; the
/// selector and route list (autons[]) are in src/auton_selector.cpp.
void runAuton();
/// True while runAuton() is running. The driver button task in initialize() waits on it.
extern bool autonRunning;
/// Controller auton picker: Left/Right to choose, X to lock in. initialize() waits on it,
/// except on a competition switch/field, where it returns right away.
void autonSelector();
extern bool pickingAuton;
/// Alliance color: true = red, false = blue. Defined in auton_selector.cpp and set by the
/// selector (brain center button / controller Up). Read it anywhere for color sensor logic.
extern bool isRed;
/// Flips isRed (does nothing once the auton is locked in).
void toggleAlliance();
/// Brain left/right buttons step through the autons. Call after pros::lcd::initialize().
void registerBrainAutonSelector();
/// Controller Left/Right picker for competition_initialize(); runs until PROS ends it.
void competitionAutonSelector();
/// For autonomous(): runs the selected route. The route sets its own start pose.
void runSelectedAuton();

// Tuning routines, callable from opcontrol() for testing.
void darwin_test();
void frictiontest();
void torquetest();
void tuningPID();
void spinTest();
void testing();
/// Distance sensor offset tuner (src/lib/offset_tuner.cpp). Blocks until B. Put the robot's center
/// exactly at (x, y) facing heading (degrees, 0 = +Y, clockwise), square to the walls; it calculates
/// the offset each sensor needs to read exactly that. Pick a pose with the sensors close to walls.
void offsetTuner(double x, double y, double heading);
/// Distance sensor noise test (src/lib/sensor_noise_test.cpp). Blocks until B. Park the robot facing
/// walls, press A to measure; shows each sensor's average and spread (sigma) for Tuning.
void sensorNoiseTest();
/// True while offsetTuner() or sensorNoiseTest() runs, so the controller pose line stays out of the way.
extern bool tuningToolActive;

// PID auto tuners, Astrom-Hagglund relay method (src/lib/pid_autotuner.cpp). Blocking; call from
// opcontrol() before its loop. B aborts. Brain lines 5-7 and the PROS terminal show kP, kI, kD
// and windup. All three tuners work the same way.
// maxPower is the relay output (out of 127); lower it if it says RERUN or the wheels slip.
void tuneCascadePID(float targetInches = 4, float maxPower = 80);
void tuneAngularPID(float targetDeg = 90, float maxPower = 60);
void tuneLateralPID(float targetInches = 24, float maxPower = 60);
/// Hand-tune-style angular tuner: runs real 90/180 turns, nudges kP/kD from the values in
/// angular_controller, keeps what lands better. ~5 s per try. B stops and keeps the best so far.
void autoTuneAngular(int maxTries = 24);
/// Brain screen layout (8 lines). Only the screen task in initialize() touches pros::lcd;
/// everyone else calls screenPrint() with one of these lines.
///   0  pose (x, y, heading)                screen task
///   1  front sensor + cascade height       screen task
///   2  color sort: alliance, hue, prox     screen task
///   3  auton selection                     auton_selector.cpp
///   4  localization status                 UKF / pose fusion / wall printer
///   5-7 tools and tuners                   pid_autotuner, offset_tuner, noise test, autons tests
/// Controller (3 lines, ~15 chars): while picking the auton the selector owns line 2. After that
/// the screen task shows the sort color on line 0 and the pose on line 2. Tuning tools that set
/// tuningToolActive get all three lines.
constexpr int SCREEN_AUTON = 3;
constexpr int SCREEN_LOCALIZATION = 4;
constexpr int SCREEN_TOOL = 5; // tools use SCREEN_TOOL, SCREEN_TOOL + 1, SCREEN_TOOL + 2
/// Thread-safe brain screen print for lines 3-7 (the screen task draws it).
/// Use this instead of pros::lcd::print anywhere outside the screen task.
void screenPrint(int line, const char* fmt, ...);

// Read by the screen task in main.cpp to show the spin test readout.
extern bool spinTestActive;
extern double spinTestRotation;
extern double spinTestPeakRate;



void manualToggle();



void rotationChassisPID();
void linearChassisPID();

/// Wall reset from the distance sensors (src/lib/distance_reset.cpp). Uses the current odom pose to
/// pick which wall each sensor faces, then sets x and/or y from the readings, even if they disagree
/// with odom. Heading is left alone. Averages `samples` readings (~35 ms each), so it blocks briefly.
/// Returns true if any axis was corrected.
/// `heading` (degrees, 0 = +Y, clockwise) sets the heading first, e.g. distanceReset(180) at the
/// start of opcontrol. Leave it out (NAN) to keep the current heading.
/// `skipSensor` ignores one sensor for this reset, e.g. distanceReset(NAN, true, true, 5, &leftSensor).
bool distanceReset(double heading = NAN, bool resetX = true, bool resetY = true, int samples = 5,
                   const pros::Distance* skipSensor = nullptr);
/// Starts a task that keeps printing the distance-sensor x/y on brain line 7 (doesn't move odom).
void startWallEstimatePrinter();
/// Starts a task that blends the distance sensors into LemLib's odom with a per-axis Kalman gain.
/// Odom stays the default; the gain grows the farther the robot drives without a wall fix.
/// Prints the gains and odom sigma on brain line 7, so don't also run startWallEstimatePrinter().
void startPoseFusion();
/// Set false to pause the blending (odom uncertainty still grows while paused).
extern bool poseFusionEnabled;

/// Localization: true = the UKF (src/lib/localization/ukf_task.cpp), false = startPoseFusion() above.
inline constexpr bool USE_UKF = true;
/// Starts the UKF task: tracking wheels + IMU + distance sensors -> chassis.setPose() every 10 ms.
/// A chassis.setPose() from anywhere else (auton start pose, distanceReset()) restarts the filter there.
/// Prints its uncertainty on brain line 7 and logs to /usd/ukf_log.csv if an SD card is in.
/// Robot geometry and tuning: include/localization/robot_config.hpp.
void startUkf();
/// Set false to pause the UKF; LemLib's odometry runs alone and the UKF picks up from there.
extern bool ukfEnabled;

void closeClaw(int timeoutMs, double cascadeLift, int liftDelayMs);
void openClaw(int lowerMs, bool async);


void NearSideAutonOneStack();
void SkillsAuton();
void FarSideAutonAWP();
void FarSideAutonNoDiagonal();

