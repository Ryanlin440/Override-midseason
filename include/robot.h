/* robot.h

   A shared list of every motor, sensor and part on the robot, so any file can use them.
   The parts themselves are set up once in src/main.cpp. This file just tells the other
   files (like src/autons.cpp) that they exist.

   The autonomous routes live in src/autons.cpp and are picked inside runAuton(), so adding
   a new route never means changing this file. */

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
/* Looks up a distance sensor by its name ("front", "left", "right") from the list in main.cpp.
   Gives back nothing if no sensor has that name. */
pros::Distance* distanceSensorFor(const char* name);


/* The turning sensor (IMU), with a fix for a small error it has.
   Our turning sensor reports slightly less turning than really happened, and the amount is
   different for left turns and right turns. This wrapper stretches each bit of turning by the
   right amount for its direction and keeps a running total, so the odometry gets true degrees.
   Measured with spinTest() at full speed: 10 turns left read about 3588 degrees and 10 turns
   right read about 3581, instead of 3600. */
class ScaledImu : public pros::Imu {
  public:
    /* Sets up the turning sensor on a port, with the stretch amounts for left and right turns. */
    ScaledImu(std::uint8_t port, double leftScale, double rightScale)
        : pros::Imu(port), leftScale(leftScale), rightScale(rightScale) {}
    /* Gives back the total amount the robot has turned, in degrees, with the left/right fix applied.
       Turning right (clockwise) counts up. If the sensor is still starting up or has an error,
       it passes that bad reading straight through. */
    double get_rotation() const override {
        double raw = pros::Imu::get_rotation();
        if (!std::isfinite(raw)) return raw;
        std::lock_guard<pros::Mutex> lock(mutex);
        double delta = raw - lastRaw;
        scaled += delta * (delta > 0 ? rightScale : leftScale);
        lastRaw = raw;
        return scaled;
    }
    /* Gives back which way the robot is facing, from 0 up to 360 degrees (with the fix applied). */
    double get_heading() const override {
        double heading = std::fmod(get_rotation(), 360.0);
        return heading < 0 ? heading + 360.0 : heading;
    }
    /* Restarts the turning sensor. The sensor's reading jumps back to zero, so our running total
       starts over at zero too. */
    std::int32_t reset(bool blocking = false) const override {
        std::int32_t result = pros::Imu::reset(blocking);
        zero();
        return result;
    }
    /* Sets the current turn amount to zero. Our running total starts over at zero too. */
    std::int32_t tare_rotation() const override {
        std::int32_t result = pros::Imu::tare_rotation();
        zero();
        return result;
    }
  private:
    /* Clears the running total back to zero. */
    void zero() const {
        std::lock_guard<pros::Mutex> lock(mutex);
        lastRaw = 0;
        scaled = 0;
    }
    double leftScale;  /* stretch amount for left turns */
    double rightScale; /* stretch amount for right turns */
    mutable pros::Mutex mutex;
    mutable double lastRaw = 0; /* the sensor's last reading, before the fix */
    mutable double scaled = 0;  /* the running total, after the fix */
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
/* Moves the cascade (lift) to a height in inches. Normally it runs in the background so the
   robot can drive at the same time. A newer lift command cancels an older one. */
void moveCascadeTo(double target, int timeoutMs = 2000, bool async = true);
/* Waits until every lift move still going has finished (reached its height or ran out of time). */
void waitForCascade();
/* Stops any lift move still going. Use it before moving the lift by hand. */
void stopCascadeMove();
/* Below this height (inches), the lift is gently pushed down instead of held, so the rubber
   bands can't pop it back up. Above it, the lift just holds still. */
constexpr float CASCADE_HOLD_DOWN_ZONE_IN = 2.f;
/* How hard that gentle push is (out of 127). Raise it if the bands still lift it up,
   lower it if the motors get hot. */
constexpr int CASCADE_HOLD_DOWN_POWER = 15;
/* How hard a lift move aimed at the bottom pushes for the last stretch (inside the hold-down zone),
   instead of the PID, which gets too weak near the bottom to beat the rubber bands (out of 127). */
constexpr int CASCADE_FINAL_PUSH_POWER = 100;
/* Stops the lift: gently pushes it down near the bottom, holds it still anywhere else. */
void cascadeIdle();
/* How high (inches) the lift goes up after the claw grabs something. */
constexpr double GRAB_LIFT_IN = 4;

constexpr float HS_AXLE_DIAMETER = 0.8f; 
/* Was 2.355. Multiplied by 1.234 after measuring real heights (7.8 -> 9, 15.13 -> 19.5, 18.57 -> 22.5). */
constexpr float CASCADE_TRAVEL_SCALE = 2.906f;
/* How many inches the lift moves for each degree its sensor turns. */
constexpr float INCHES_PER_DEGREE = (HS_AXLE_DIAMETER * 3.14159f) / 360.0f * CASCADE_TRAVEL_SCALE;
/* The height (inches) the lift reads when it's sitting on its bottom stop. 0 means the bottom
   stop is the bottom. Only change it if 0 should be somewhere else. */
constexpr float CASCADE_HARDSTOP_IN = 0.0f;
/* Drives the lift down until it hits its bottom stop, then calls that spot zero. This is needed
   because the rubber bands make the lift's starting spot different every time the robot turns on.
   Waits until done. Does nothing if it has already been done since the robot turned on. */
void homeCascade(int timeoutMs = 1500);
/* Same as homeCascade(), but in the background so the robot can start driving right away.
   Lift moves wait for it to finish first. */
void homeCascadeAsync(int timeoutMs = 1500);
/* True once the lift has found its bottom and been zeroed since the robot turned on. */
extern bool cascadeHomed;

/* Gives back how high the lift is, in inches. */
float getCascadeInches();
/* Gives back how much power to use when driving the lift down. */
float cascadeDownSpeed();

extern pros::adi::DigitalOut claw;
extern bool clawBool;
extern pros::adi::DigitalOut toucher;
extern pros::adi::DigitalOut wedge;


/* The toggle: a motor plus a color sensor that turns game pieces until our alliance color faces out. */
extern pros::Motor toggleMotor;
extern pros::Optical toggleSensor;
/* Starts the automatic color sorter in the background (when the robot turns on). */
void startAutoToggle();
/* True = the automatic sorter controls the toggle motor. Set it to false before running the
   toggle motor yourself, and back to true to hand it back. */
extern bool autoToggleEnabled;
/* True when something is in front of the toggle's color sensor and it shows our alliance color. */
bool toggleSeesOurs();
/* How fast (rpm) the toggle spins while looking for our color. */
int toggleSearchRpm();
/* How far (degrees) the toggle kept rolling after it saw our color. Shown on screen for testing. */
extern double toggleLastTravel;


/* The driver's controller. */
extern pros::Controller controller;

/* ------------- autonomous (autons.cpp, auton_selector.cpp) ------------- */
/* Runs the autonomous route that was picked. */
void runAuton();
/* True while an autonomous route is running. */
extern bool autonRunning;
/* Lets the driver pick the autonomous route on the controller before a match. */
void autonSelector();
/* True while the driver is still picking a route. */
extern bool pickingAuton;
/* Our alliance color: true = red, false = blue. Used by the color sorter. */
extern bool isRed;
/* Switches between red and blue alliance. */
void toggleAlliance();
/* Hooks up the brain's screen buttons so they can pick the route too. */
void registerBrainAutonSelector();
/* Route picker that runs while the robot waits on the field before the match. */
void competitionAutonSelector();
/* Runs the picked route at the start of the match. */
void runSelectedAuton();

/* Test and tuning routines. Turn them on from opcontrol() when testing. */
/* Drives forward full speed until the front sensor is close to a wall, showing distance each 0.1 s. */
void darwin_test();
/* Drives forward for half a second, then lets the robot coast to see how fast it slows down. */
void frictiontest();
/* Runs the left drive motors at a power you set with Up/Down while R2 is held. */
void torquetest();
/* Turns the robot to 90, 180, 270 and back to 0 degrees, to check the turning settings. */
void tuningPID();
/* Turning-sensor accuracy test: spin the robot by hand and compare the reading to real turns. */
void spinTest();
/* A spot for trying out new code. Shows up as "Testing" in the route list. */
void testing();
/* Tool for finding exactly where each distance sensor sits on the robot. Put the robot's center
   exactly at (x, y), facing heading (degrees, 0 = straight up the field, turning right counts up),
   square to the walls, with the sensors close to walls. Press B to stop. */
void offsetTuner(double x, double y, double heading);
/* Tool for measuring how much each distance sensor's readings jump around. Park the robot facing
   walls and press A to measure. Press B to stop. */
void sensorNoiseTest();
/* True while one of the tools above is using the screen and controller. */
extern bool tuningToolActive;

/* Automatic tuners (PID) that find good settings for the lift, turning and driving.
   They wait until done. Press B to stop. maxPower is how hard they push (out of 127);
   lower it if the tuner says RERUN or the wheels slip. */
/* Finds good lift settings. */
void tuneCascadePID(float targetInches = 4, float maxPower = 80);
/* Finds good turning settings. */
void tuneAngularPID(float targetDeg = 90, float maxPower = 60);
/* Finds good driving-straight settings. */
void tuneLateralPID(float targetInches = 24, float maxPower = 60);
/* Tunes turning by trying real turns and keeping whichever settings did best. */
void autoTuneAngular(int maxTries = 24);
/* Brain screen layout (8 lines):
     0    where the robot is (x, y, facing)
     1    front distance sensor and lift height
     2    color sorter: alliance, color seen, how close
     3    picked auton
     4    position tracker status
     5-7  tools and tuners
   Only one part of the code draws the screen. Everything else sends text with screenPrint(). */
constexpr int SCREEN_AUTON = 3;
constexpr int SCREEN_LOCALIZATION = 4;
constexpr int SCREEN_TOOL = 5; /* tools use lines 5, 6 and 7 */
/* Puts a line of text on the brain screen (lines 3-7). Use this instead of writing to the screen directly. */
void screenPrint(int line, const char* fmt, ...);

/* Spin test readings, shown on the screen while spinTest() runs. */
extern bool spinTestActive;
extern double spinTestRotation;
extern double spinTestPeakRate;



/* Runs the toggle by hand while the driver holds a button. */
void manualToggle();



/* Test that turns the robot to a few headings, to check the turning settings. */
void rotationChassisPID();
/* Test that drives the robot forward and back, to check the driving settings. */
void linearChassisPID();

/* Uses the distance sensors to measure how far the robot is from the walls, and fixes the
   robot's position to match. Can also set which way it's facing first. */
bool distanceReset(double heading = NAN, bool resetX = true, bool resetY = true, int samples = 5,
                   const pros::Distance* skipSensor = nullptr);
/* Keeps showing the position the distance sensors measure, without changing anything. */
void startWallEstimatePrinter();
/* Older position fixer: slowly blends distance sensor readings into the robot's position in the background. */
void startPoseFusion();
/* Set to false to pause the older position fixer. */
extern bool poseFusionEnabled;

/* true = use the position tracker (UKF), false = use the older position fixer above. */
inline constexpr bool USE_UKF = true;
/* Starts the position tracker in the background. It combines the tracking wheels, turning
   sensor and distance sensors to figure out where the robot is. */
void startUkf();
/* Set to false to pause the position tracker. */
extern bool ukfEnabled;
/* Writes a short label into the position tracker's log, to find that moment later. */
void ukfMark(const char* label);
/* Starts saving the position tracker's log in the brain's memory (for when there's no SD card),
   up to about 3 minutes. To get it off the robot: plug a USB cable into the BRAIN (the controller's
   wireless link is far too slow), run `pros terminal > run.txt`, then call ukfDumpRecording(),
   then run `tools/ukf_tool replay run.txt` (or fit). */
void ukfRecordStart();
/* Stops saving the log. */
void ukfRecordStop();
/* Stops saving and prints the saved log to the computer. */
void ukfDumpRecording();
/* Test drive (about 50 seconds) that collects data for fine-tuning the position tracker.
   Set the robot square to a wall with the FRONT sensor 6-10 inches from it and 30 inches of
   open space behind it. Then use tools/ukf_tool fit on the log. */
void ukfCalibration();

/* Lowers the lift, opens the claw to let go, then sends the lift back to the bottom. */
void openClaw(int lowerMs, bool async);


/* The autonomous routes (in autons.cpp). */
void SkillsAuton();
void NearOneStack();
void FarOneStack();
void NearTwoStack();
void FarTwoStack();
void NearAWP();
void FarAWP();
void NearWallPinsMiddleStack();
void FarWallPinsMiddleStack();
void skillsDriver();

void hueIsRed();