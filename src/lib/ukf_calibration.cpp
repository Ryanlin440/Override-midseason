/* Calibration run for the position tracker (UKF), the filter that combines sensors to figure out
   where the robot is. The robot drives a set routine on its own and records everything, labeling
   each part. Then `tools/ukf_tool fit` on the laptop uses that recording to measure, from real data:
     - how late the distance sensor readings arrive (sensorLatencyMs): compares the front sensor's
       readings while driving at the wall to where the tracking wheels say the robot was
     - how far ahead or behind the IMU is compared to the tracking wheels (imuLeadMs): when spinning
       in place, the sideways tracking wheel should roll an exact amount for each degree turned;
       anything extra that rises and falls with turning speed means their timing is off
     - whether the tracking wheels measure distance correctly at different speeds: compares the
       wall distance before and after each drive (robot parked, so the reading is accurate) to how
       far the wheel says it rolled
     - how much a fast spin shifts the robot

   Setup: robot straight against a wall, with the FRONT sensor facing it 6-10 in away (closer is more
   accurate, since the sensor's error is about 5% of the distance), about 30 in of open space behind,
   and room to spin.

   How to run:
     1. Call ukfCalibration() from opcontrol(). No SD card needed: the run is saved in the brain's memory.
     2. When it's done, plug a USB cable into the BRAIN and run `pros terminal > cal.txt` on the laptop.
     3. Press A on the controller (or tap the brain screen) and wait for "@L # end" to show up.
     4. Press Ctrl-C, then run `tools/ukf_tool fit cal.txt`.
   If an SD card is in, the same recording is also saved to /usd/ukf_log.csv. */

#include <cmath>
#include <cstdio>

#include "pros/screen.hpp"
#include "robot.h"

namespace {

constexpr double kDriveInches = 20;
constexpr int kSettleMs = 1500; /* how long to sit still, in ms: long enough for about 40 clean wall readings */
const int kPowers[] = {50, 90, 127};

/* Stops the robot, labels this moment in the recording, and waits for it to sit still. */
void settle(const char* label) {
    chassis.arcade(0, 0, true);
    ukfMark(label);
    pros::delay(kSettleMs);
}

/* Drives straight forward (or backward, if inches is negative) by the given distance, measured
   by the vertical tracking wheel, and labels the start in the recording. It uses a fixed motor
   power instead of the usual driving code, so we test exactly that speed. It steers a little to
   keep pointing the same way. Gives up after 3 seconds. */
void drive(double inches, int power, const char* label) {
    ukfMark(label);
    double startWheel = vertical_tracking_wheel.getDistanceTraveled();
    double startRot = imu.get_rotation();
    int sign = inches > 0 ? 1 : -1;
    uint32_t start = pros::millis();
    while (std::fabs(vertical_tracking_wheel.getDistanceTraveled() - startWheel) < std::fabs(inches) &&
           pros::millis() - start < 3000) {
        double headingErr = imu.get_rotation() - startRot;
        chassis.arcade(sign * power, (int)(-3 * headingErr), true);
        pros::delay(10);
    }
    chassis.arcade(0, 0, true);
}

/* Spins in place by the given number of degrees (positive = clockwise) at a fixed motor power,
   and labels the start in the recording. It stops a little early at higher powers (0.15 degrees
   for each unit of power) because the robot keeps turning a bit after the motors stop.
   Gives up after 5 seconds. */
void spin(double degrees, int power, const char* label) {
    ukfMark(label);
    double startRot = imu.get_rotation();
    int sign = degrees > 0 ? 1 : -1;
    uint32_t start = pros::millis();
    while (std::fabs(imu.get_rotation() - startRot) < std::fabs(degrees) - 0.15 * power &&
           pros::millis() - start < 5000) {
        chassis.arcade(0, sign * power, true);
        pros::delay(10);
    }
    chassis.arcade(0, 0, true);
}

} // namespace

/* The full calibration run (see the top of this file for setup and how to use it).
   Holds the motors in place when stopped, turns on the position tracker, and starts recording.
   Then, at three motor powers (50, 90, 127): drives back 20 in and forward 20 in, resting after each.
   Then at each power: spins two full turns clockwise and two counterclockwise, resting and turning
   back to face the wall after each, so the parked front sensor reading can be compared fairly.
   When finished, it stops recording and puts the brakes back how they were. Then it waits:
   A (or tapping the brain screen) prints the recording to the laptop (press again if some got lost),
   and B ends it. */
void ukfCalibration() {
    pros::MotorBrake oldBrake = left_motors.get_brake_mode();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    ukfEnabled = true;
    double startHeading = chassis.getPose().theta;
    screenPrint(SCREEN_TOOL, "UKF cal running - stand clear");
    ukfRecordStart();
    pros::delay(50); /* gives the position tracker time to start the recording before we label anything */

    settle("cal_start");
    char label[32];
    for (int power : kPowers) {
        std::snprintf(label, sizeof label, "cal_back_%d", power);
        drive(-kDriveInches, power, label);
        settle("cal_settle");
        std::snprintf(label, sizeof label, "cal_fwd_%d", power);
        drive(kDriveInches, power, label);
        settle("cal_settle");
    }
    for (int power : kPowers) {
        for (int dir : {1, -1}) {
            std::snprintf(label, sizeof label, "cal_spin_%d_%s", power, dir > 0 ? "cw" : "ccw");
            spin(dir * 720.0, power, label);
            settle("cal_settle");
            ukfMark("cal_square");
            chassis.turnToHeading(startHeading, 1500, {.maxSpeed = 60}, false);
            settle("cal_settle");
        }
    }
    ukfMark("cal_done");
    pros::delay(50);
    ukfRecordStop();
    chassis.setBrakeMode(static_cast<pros::motor_brake_mode_e>(oldBrake));

    screenPrint(SCREEN_TOOL, "UKF cal done. USB cable into the brain,");
    screenPrint(SCREEN_TOOL + 1, "pros terminal > cal.txt, then press A");
    std::printf("UKF cal done. Run `pros terminal > cal.txt`, then press A or tap the brain screen.\n");
    while (true) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) break;
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A) ||
            pros::screen::touch_status().touch_status == pros::E_TOUCH_PRESSED) {
            screenPrint(SCREEN_TOOL, "UKF cal: printing log...");
            screenPrint(SCREEN_TOOL + 1, "");
            ukfDumpRecording();
            screenPrint(SCREEN_TOOL, "UKF cal: printed. A = print again,");
            screenPrint(SCREEN_TOOL + 1, "B = done. tools/ukf_tool fit cal.txt");
        }
        pros::delay(20);
    }
    screenPrint(SCREEN_TOOL, "");
    screenPrint(SCREEN_TOOL + 1, "");
}
