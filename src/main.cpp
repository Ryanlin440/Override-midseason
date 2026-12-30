#include "main.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/adi.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/optical.h"
#include "robot.h"
#include "localization/robot_config.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
/* Sets up the L1 claw button (written further down in this file). */
void L1Button();
pros::MotorGroup right_motors({-11, 12, 13}, pros::MotorGearset::blue);
pros::MotorGroup left_motors({-20, -19, 18}, pros::MotorGearset::blue); 
/* The drive base: which motors, how far apart the wheels are, wheel size and speed. */
lemlib::Drivetrain drivetrain(&left_motors, /* left side motors */
                              &right_motors, /* right side motors */
                              8.7, /* distance between the left and right wheels, in inches */
                              lemlib::Omniwheel::NEW_275, /* 2.75 inch omni wheels */
                              450, /* drive wheel speed, in rpm */
                              2 /* how much the robot can slide sideways (2 for now) */
);

// pros::Distance backSensor(20);
pros::Distance frontSensor(6);
pros::Distance leftSensor(7);
pros::Distance rightSensor(1);


/* Turning sensor on port 4. The two numbers fix its small left-turn and right-turn errors
   (measured with spinTest(), about 90% at half speed and 10% at full speed). */
ScaledImu imu(4, 1.00375, 1.00436);
pros::Rotation vertical_rotation_sensor(-10);
pros::Rotation horizontal_rotation_sensor(-9);
/* Size of the tracking wheels, in inches. When we pushed the robot 96 inches, the wheels
   (set to 2.125) said 102 inches, so 2.125 x 96 / 102 = 2.0.
   To measure again: push the robot a known distance, then new size = this size x real distance / what it read. */
constexpr float TRACKING_WHEEL_DIAMETER = 2.0f;
// lemlib::TrackingWheel ohh(&vertical_rotation_sensor, lemlib::Omniwheel::NEW_2); //////////    check this later

/* The tracking wheels. The last number is how far each wheel sits from the robot's center, in inches. */
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation_sensor, TRACKING_WHEEL_DIAMETER, -1.55);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation_sensor, TRACKING_WHEEL_DIAMETER, -6.75);

// lemlib::TrackingWheel horizontal_tracking_wheel(&vertical_rotation_sensor, TRACKING_WHEEL_DIAMETER, -1.55);
// lemlib::TrackingWheel vertical_tracking_wheel(&horizontal_rotation_sensor, TRACKING_WHEEL_DIAMETER, -6.75);

/* =====================================================================================================
   ROBOT MEASUREMENTS FOR POSITION TRACKING. Every hardware number that the position tracker,
   distanceReset(), offsetTuner() and sensorNoiseTest() use lives here, and only here.
   Update this when the robot is rebuilt. (The tracker's tuning settings, which aren't about
   hardware, are in include/localization/robot_config.hpp.)

   Sensor spots are measured in inches from the robot's center to the front face of the sensor:
   + right means to the right of center, + forward means toward the front.
   Angle is which way the sensor points, in degrees turning right from the robot's front
   (front 0, right 90, back 180, left 270).
   maxRange is the farthest reading we trust. All are set to 36 inches: past that, test runs
   showed the sensors seeing goals and game pieces instead of the wall. If you ever raise them,
   the right sensor is fine up to 69 inches and the left one is bad past about 50 inches. */
/* One distance sensor and its measurements on the robot. */
struct DistanceSensorEntry {
    pros::Distance* device;
    loc::DistanceSensorConfig cfg; /* name, right, forward, angle, maxRange */
};
/* The list of distance sensors used for position tracking. */
static const DistanceSensorEntry DISTANCE_SENSORS[] = {
    /*  device         name     right        forward       angle  maxRange */
    {&frontSensor, {"front",  -3.75,        0.4 + 1.25,     0,    36}},
    {&rightSensor, {"right",   3.55,       -0.5,           90,    36}},
    {&leftSensor,  {"left",   -3.15 - 0.46, -0.5,          270,    36}},
};

/* Gathers up all the robot's measurements for the position tracker:
   - fieldHalf: half the field's width, measured inner wall to inner wall
   - robotWidth / robotLength: the robot's outside size (width still needs re-measuring on the rebuilt robot)
   - the distance sensors from the list above
   - the tracking wheel spots, taken straight from the tracking wheels set up above
   - timing: sensorLatencyMs is how late a distance reading shows up after it was measured;
     imuLeadMs is how far the turning sensor runs ahead of the tracking wheels (+ = ahead);
     loopMs is how often the tracker updates. Find the first two with ukfCalibration() and
     tools/ukf_tool fit (see src/lib/ukf_calibration.cpp). */
loc::RobotConfig loc::robotConfig() {
    loc::RobotConfig c;
    c.fieldHalf = 140.5 / 2;
    c.robotWidth = 11.5;     /* TODO measure the rebuilt robot */
    c.robotLength = 15.25;
    for (const DistanceSensorEntry& e : DISTANCE_SENSORS) c.sensors.push_back(e.cfg);
    c.odom.verticalWheelRight = vertical_tracking_wheel.getOffset();
    c.odom.horizontalWheelForward = horizontal_tracking_wheel.getOffset();
    c.sensorLatencyMs = 0;  /* ukf_tool fit, 2026-12-30 (was 25). Try 10-15 if corrections lag at speed. */
    c.imuLeadMs = -5;       /* ukf_tool fit, 2026-12-30 (two runs gave -4 and -5) */
    c.loopMs = 10;
    return c;
}

/* Finds a distance sensor by its name ("front", "left", "right") in the list above.
   Gives back nothing if no sensor has that name. */
pros::Distance* distanceSensorFor(const char* name) {
    for (const DistanceSensorEntry& e : DISTANCE_SENSORS)
        if (std::strcmp(name, e.cfg.name) == 0) return e.device;
    return nullptr;
}

/* The cascade (lift): two 11-watt motors and a rotation sensor. */
pros::MotorGroup cascade ({16, -15}, pros::v5::MotorGears::blue);
pros::Rotation cascade_sensor(3);
/* Lift controller settings. Was (48.7, 4, 389); changed when CASCADE_TRAVEL_SCALE was corrected by 1.234. */
lemlib::PID cascade_pid(48.7,4,300,0);
/* Gives back how high the lift is, in inches, by turning the rotation sensor's reading into inches.
   0 is wherever the lift sat when the robot turned on and the sensor was reset. */
float getCascadeInches() {
    return (cascade_sensor.get_position() / 100.0f) * INCHES_PER_DEGREE + CASCADE_HARDSTOP_IN;
}
/* moveCascadeTo() is in autons.cpp, under "Helper functions for robot mechanics". */
pros::Motor toggleMotor(-8,pros::v5::MotorGears::green);
pros::Optical toggleSensor(2);
bool clawBool = false; /* false = claw open, true = claw closed */
pros::adi::DigitalOut claw(4, clawBool);
pros::Distance clawSensor(17);

pros::adi::DigitalOut toucherLeft(2, false);
pros::adi::DigitalOut toucherRight(1, false);

pros::adi::DigitalOut wedge(3, false);
bool wedgeBool = false;
bool toucherLeftBool = false;
bool toucherRightBool = false;



/* The sensors the robot uses to keep track of where it is: one forward-rolling tracking wheel,
   one sideways tracking wheel, and the turning sensor. There is no second wheel of either kind. */
lemlib::OdomSensors sensors(&vertical_tracking_wheel,
                            nullptr,
                            &horizontal_tracking_wheel,
                            nullptr,
                            &imu
);
/* Settings for driving straight to a spot (the controller that steers it to the target). */
lemlib::ControllerSettings lateral_controller(8, /* how hard it pushes toward the target (kP) */
                                              .0, /* extra push that builds up over time (kI) */
                                              30, /* braking as it gets close, so it doesn't overshoot (kD) */
                                              0, /* limit on that built-up push */
                                              1, /* counts as "there" within this many inches... */
                                              100, /* ...for this many milliseconds */
                                              3, /* or within this many inches... */
                                              500, /* ...for this many milliseconds */
                                              0 /* limit on how fast it speeds up (0 = no limit) */
);


// lemlib::ControllerSettings lateral_controller(6, // proportional gain (kP)
//                                               0.01, // integral gain (kI)
//                                               30, // derivative gain (kD)
//                                               5, // anti windup
//                                               1, // small error range, in inches
//                                               100, // small error range timeout, in milliseconds
//                                               3, // large error range, in inches
//                                               500, // large error range timeout, in milliseconds
//                                               0 // maximum acceleration (slew)
// );

/* Settings for turning to face a direction. */
lemlib::ControllerSettings angular_controller(2.4, /* how hard it pushes toward the target (kP) */
                                              0, /* extra push that builds up over time (kI); was .05 */
                                              17, /* braking as it gets close, so it doesn't overshoot (kD); was 24 */
                                              0, /* limit on that built-up push */
                                              1, /* counts as "there" within this many degrees... */
                                              100, /* ...for this many milliseconds */
                                            3, /* or within this many degrees... */
                                              300, /* ...for this many milliseconds */
                                              0 /* limit on how fast it speeds up (0 = no limit) */
);

/* How the forward/back joystick turns into drive power during driver control.
   (This one and the steering one below were both 1.019 before.) */
lemlib::ExpoDriveCurve throttle_curve(3, /* ignore stick moves smaller than this (out of 127) */
                                     10, /* smallest power that actually moves the robot (out of 127) */
                                     1.025 /* how curved the stick response is */
);
/* How the turning joystick turns into turning power during driver control. */
lemlib::ExpoDriveCurve steer_curve(3, /* ignore stick moves smaller than this (out of 127) */
                                  10, /* smallest power that actually moves the robot (out of 127) */
                                  1.04 /* how curved it is: higher = gentler turning near the middle of the stick (was 1.025) */
);
/* The whole drive base, put together from all the settings above. */
lemlib::Chassis chassis(drivetrain,
                        lateral_controller,
                        angular_controller,
                        sensors,
                        &throttle_curve, 
                        &steer_curve
);
pros::Controller controller(pros::E_CONTROLLER_MASTER);

/* Writing to the brain screen from two places at the same time scrambles it and can crash the
   brain. So only the screen loop in initialize() draws on it. Everything else calls screenPrint(),
   which saves the text for the screen loop to draw on lines 3-7. The line layout is in robot.h,
   next to SCREEN_AUTON. */
constexpr int FIRST_MESSAGE_LINE = SCREEN_AUTON;
constexpr int MESSAGE_LINES = 8 - FIRST_MESSAGE_LINE;
pros::Mutex screenMutex;
char screenMessages[MESSAGE_LINES][48] = {};

/* Saves a line of text (up to 47 letters) for the brain screen, lines 3 to 7.
   The screen loop in initialize() draws it. Lines outside 3-7 are ignored. */
void screenPrint(int line, const char* fmt, ...) {
    if (line < FIRST_MESSAGE_LINE || line > 7) return;
    char buf[48];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    screenMutex.take();
    std::strcpy(screenMessages[line - FIRST_MESSAGE_LINE], buf);
    screenMutex.give();
}

/* Left over from the PROS starter project: shows or hides "I was pressed!" on screen line 2.
   Nothing uses it right now. */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

int pressNum = 0;
/* When false, the screen loop stops drawing so a tool can use the screen. */
bool printingDistances = true;
bool armNeedsDown = true;
bool isScoring = false;
/* How long the color sensor looks for each reading, in milliseconds. Lower = fresher colors.
   Make it lower if the toggle doesn't stop fast enough. */
int opticalRefreshRate = 10;
/* Runs once, as soon as the program starts. Everything else waits for it to finish.
   - Starts the brain screen and hooks up the brain buttons for picking the auton.
   - Starts up the drive sensors, sets the lift's current spot as zero, and makes the lift hold still.
   - Sets up the toggle's color sensor (light on full, quick readings) and starts the automatic
     color sorter, so we aren't touching the toggle by hand when the match starts.
   - Starts the screen loop in the background. About every 40 ms it draws:
       brain line 0: where the robot is (x, y, facing)
       brain line 1: front/left/right distance sensors in inches ("---" if nothing is seen) and lift height
       brain line 2: alliance color, sorter mode, the color and closeness the toggle sensor sees,
                     and how far the toggle rolled after stopping
       brain lines 3-7: text saved by screenPrint()
     It also shows the robot's spot, facing and sort color on the controller, one line every 60 ms,
     because the controller ignores messages sent less than about 50 ms apart. It leaves the
     controller alone while the auton picker, a tuning tool, or a field waiting period is using it.
     During spinTest() it shows the spin test readout instead.
   - Starts the position tracker (or the older position fixer).
   - Starts a background loop for driver buttons. It waits until the auton is picked and stays out
     of the way during auton and while waiting on a field (so the arrows that pick the auton
     don't also open the claw). Right now it has nothing else in it.
   - Runs the auton picker, then, if not plugged into a field, runs the picked route right away. */
void initialize() {
    pros::lcd::initialize();
    registerBrainAutonSelector();
    chassis.calibrate();
    cascade_sensor.reset_position();
    cascade.move_velocity(0);
    cascade.set_brake_mode_all(pros::MotorBrake::hold);


    toggleSensor.set_led_pwm(70);
    pros::delay(300);
    toggleSensor.set_integration_time(opticalRefreshRate);
    toggleSensor.disable_gesture();
    toggleMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    // pros::delay(100);
    // claw.set_value(true);
    isRed=true;
    startAutoToggle();

    pros::Task screenTask([&]() {
        while (true) {
            if (not printingDistances) {
                pros::delay(40);
                continue;
            }
            if (spinTestActive) {
                double rotation = spinTestRotation;
                double turns = std::round(std::fabs(rotation) / 360.0);
                pros::lcd::print(0, "SPIN TEST  A=zero B=exit");
                pros::lcd::print(1, "Rotation: %.2f", rotation);
                pros::lcd::print(2, "Turns: %d", (int)turns);
                if (turns > 0) {
                    pros::lcd::print(3, "Scale: %.5f", turns * 360.0 / std::fabs(rotation));
                } else {
                    pros::lcd::print(3, "Scale: spin 1+ turns");
                }
                pros::lcd::print(4, "Peak rate: %.0f deg/s", spinTestPeakRate);
                pros::delay(100);
                continue;
            }
            lemlib::Pose pose = chassis.getPose();
            double heading = std::fmod(pose.theta, 360.0);
            if (heading < 0) heading += 360.0;

            bool fieldDisabled = pros::competition::is_connected() && pros::competition::is_disabled();
            static uint32_t lastControllerPrint = 0;
            static int controllerLine = 0;
            if (!pickingAuton && !fieldDisabled && !tuningToolActive &&
                pros::millis() - lastControllerPrint >= 60) {
                if (controllerLine == 0) {
                    controller.print(0, 0, "X%6.1f Y%6.1f  ", pose.x, pose.y);
                } else if (controllerLine == 1) {
                    controller.print(1, 0, "H%6.1f         ", heading);
                } else {
                    controller.print(2, 0, "Sort %-4s %-6s", isRed ? "RED" : "BLUE",
                                     autoToggleEnabled ? "auto" : "manual");
                }
                controllerLine = (controllerLine + 1) % 3;
                lastControllerPrint = pros::millis();
            }

            pros::lcd::print(0, "X %7.2f  Y %7.2f  H %6.2f", pose.x, pose.y, heading);
            /* Turns a distance sensor reading into inches as text, or "---" if it sees nothing. */
            auto inches = [](pros::Distance& s, char* buf) {
                int mm = s.get();
                if (mm <= 0 || mm >= 9999) std::snprintf(buf, 8, "  ---");
                else std::snprintf(buf, 8, "%5.1f", mm / 25.4);
            };
            char f[8], l[8], r[8];
            inches(frontSensor, f);
            inches(leftSensor, l);
            inches(rightSensor, r);
            pros::lcd::print(1, "F %s  L %s  R %s  Casc %.2f", f, l, r, (double)getCascadeInches());
            pros::lcd::print(2, "Sort %s (%s)  hue %3.0f  prox %3d  trv %4.0f", isRed ? "RED" : "BLUE",
                             autoToggleEnabled ? "auto" : "manual", toggleSensor.get_hue(),
                             (int)toggleSensor.get_proximity(), toggleLastTravel);

            char messages[MESSAGE_LINES][48];
            screenMutex.take();
            std::memcpy(messages, screenMessages, sizeof(messages));
            screenMutex.give();
            for (int i = 0; i < MESSAGE_LINES; i++) pros::lcd::print(FIRST_MESSAGE_LINE + i, "%s", messages[i]);
            pros::delay(40);
        }
    });


    if (USE_UKF) startUkf();
    else startPoseFusion();

    pros::Task cascadeTask([&]() {
        while (pickingAuton) pros::delay(20);
        while (true) {
            bool fieldDisabled = pros::competition::is_connected() && pros::competition::is_disabled();
            if (autonRunning || fieldDisabled) {
                pros::delay(20);
                continue;
            }
         
            

            pros::delay(50);
            }
        });

    autonSelector(); 
    if (!pros::competition::is_connected()) {
        runAuton();
    }

}

/* Runs while the robot is plugged into a field or competition switch but turned off
   (before or between match periods). Does nothing. */
void disabled() {}

/* Runs while the robot waits on the field before the match. Lets the driver pick the auton
   with the controller. It is shut off automatically when the match starts. */
void competition_initialize() {
    competitionAutonSelector();
}

/* Runs at the start of a match, during the autonomous period. Turns on the position
   tracker, then runs the route that was picked. Each route sets its own starting spot. */

void autonomous() { 

    poseFusionEnabled = true;
    ukfEnabled = true;
    runSelectedAuton();
}

/* Test for the turning settings: starts at 0 degrees and turns to 90, 180 and 360,
   waiting 4 seconds after each turn so you can watch how well it stopped. */
void rotationChassisPID(){
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 1000);
    pros::delay(4000);
    chassis.turnToHeading(180, 1000);
    pros::delay(4000);
    chassis.turnToHeading(360, 1000);
    pros::delay(4000);
}

/* Test for the driving settings: drives forward 24 inches, then to 48 inches, then backs up
   to the start, waiting 5 seconds after each move so you can watch how well it stopped. */
void linearChassisPID(){
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 2000);
    pros::delay(5000);
    chassis.moveToPoint(0, 48, 2000);
    pros::delay(5000);
    chassis.moveToPoint(0, 0, 2000, {.forwards=false});
    pros::delay(5000);
}

/* True while the L1 claw button is moving the lift, so driver control doesn't stop the lift. */
bool L1Bool = false;
/* True while the driver holds B or R2 (those also drive the toggle), so the color sorter backs off. */
bool driverLiftBool = false;
/* True while the color sorter has a piece in front of its sensor (it's in charge of the toggle then). */
bool sorterHasPiece = false;
/* Gives back how much power to use when driving the lift down.
   0 if it's already below zero, a little gentler (-100) when the claw is holding something,
   and full power (-127) when the claw is open. */
float cascadeDownSpeed(){
    // float a = fmax(0, getCascadeInches());
    // return -120*pow(a,.3);
    if(getCascadeInches() < 0)return 0;
    if(clawBool) return -70;
    return -127;
}
/* What the lift does when no one is moving it. Near the bottom, it gently pushes down so the
   rubber bands can't pop it up. Anywhere higher, it stops and the motor brake holds it in place. */
void cascadeIdle() {
    if (getCascadeInches() < CASCADE_HOLD_DOWN_ZONE_IN) {
        cascade.move(-CASCADE_HOLD_DOWN_POWER); /* only the cascade holds it down; the toggle isn't spun */
    }
    else cascade.brake();
}
/* Driver control. Runs when the driver period starts (or right after initialize() when not on a field).
   It first clears autonRunning, since the field cuts off the auton at 15 seconds before the
   route can clear it itself. Keeps the position tracker on, turns off the older position fixer,
   and starts the L1 claw button. Then, about 40 times a second:
   - Left stick up/down drives, right stick left/right turns.
   - L2 flips the wedge in or out (it won't come out while a toucher is out).
   - Y flips the right toucher, the Right arrow flips the left toucher (neither comes out while the wedge is out).
   - The Left arrow fixes the robot's position using the distance sensors.
   - Down runs the toggle by hand (see manualToggle()).
   - Hold B to raise the lift. Hold R2 to lower it (it stops pushing once it reaches the bottom).
     Either one first cancels any lift move the L1 button started, so they don't fight.
   - Otherwise the lift rests (see cascadeIdle()), unless the L1 button is moving it. */
void opcontrol() {
    autonRunning = false;
    poseFusionEnabled = false;
    // offsetTuner(0, 48, 90); // robot center at (x, y) facing heading, square to the walls
    // sensorNoiseTest();
    // ukfCalibration(); // front sensor 6-10 in from a wall, 30 in clear behind; then tools/ukf_tool fit
    ukfEnabled = true;
    // tuneCascadePID(5,80); // blocks ~15 s and L1 does nothing until it's done - only enable to tune
    // tuneAngularPID(90,60);
    // rotationChassisPID();
    // tuneLateralPID(24,127);
    // pros::delay(10000000);
    // linearChassisPID();
    /*
    // loop forever
    // autonomous();
    // rotationChassisPID();
    
    
    // return;
    // while(true){
    //     arm_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //     arm_motor.move_velocity(0);
    // }
    */

    // spinTest();

    // tuningPID();
    // pros::delay(10000);
    // tuningPID();
    // pros::delay(1000000);
    
    // autonomous();
    // if (!cascadeHomed) homeCascade(); // auton already homed it on a field; driver skills / no auton didn't
    L1Button();
    while (true) {

        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        chassis.arcade(leftY, rightX);
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)){
        //     moveCascadeTo(10);
        // }else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)){
        //     moveCascadeTo(0);
        // }


        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)){
            wedgeBool = !wedgeBool;
            // if(toucherRightBool || toucherLeftBool) wedgeBool = false;
            wedge.set_value(wedgeBool);
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)){
            toucherRightBool = !toucherRightBool;
            // if(wedgeBool) toucherRightBool = false;
            toucherRight.set_value(toucherRightBool);
            
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)){
            toucherLeftBool = !toucherLeftBool;
            // if(wedgeBool) toucherLeftBool = false;
            toucherLeft.set_value(toucherLeftBool);
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)){
            distanceReset();
        }
        manualToggle();
        double cascadePos = getCascadeInches();
        
        driverLiftBool = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)
                      || controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
            stopCascadeMove();
            cascade.move(127);
            toggleMotor.move(-127);
        }
        else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){//down
            /*stopCascadeMove();
            // Only allow reverse if it is above 0
            if (cascadePos > 0.011) {
                cascade.move(cascadeDownSpeed());
            } else {
                cascadeIdle(); // at the bottom: push down gently so it stays there
            }*/
           stopCascadeMove(); /* cancel any L1 lift move, like B does */
           cascade.move(-127);
           toggleMotor.move(127);
        }
        else{
            if(!L1Bool){
                cascadeIdle();
                /* Brake the toggle, but leave it alone while the sorter is working on a piece. */
                if(autoToggleEnabled && !sorterHasPiece)
                    toggleMotor.brake();
            }
        }
        
        
        
        pros::delay(25);
    }
}



/* Starts the L1 claw button, which runs in the background so pressing L1 still works while
   the lift is moving.
   - If the claw is OPEN when you press L1: it closes as soon as the claw sensor sees something
     close enough (or about to be close enough), or when you let go of L1 if nothing was grabbed.
     After closing, the lift goes up GRAB_LIFT_IN inches.
   - If the claw is CLOSED when you press L1: holding L1 lowers the lift (it stops any lift
     still going up first). Letting go opens the claw and sends the lift to the bottom.
   Each new lift move gets a number, so an older lift move that's been replaced knows not to
   clear L1Bool when it finishes. */
void L1Button(){
    // toggleMotor.move(-50);
    //     pros::delay(2000);
    pros::Task clawTask([]() {
        constexpr int    GRAB_DIST_MM = 50; /* close enough to grab right away (mm) */
        constexpr double CLAW_CLOSE_MS = 70; /* how long the claw takes to actually close (ms) */
        constexpr int    PREDICT_MAX_MM = 304; /* only guess ahead when the object is this close (about 12 inches) */
        constexpr double MIN_APPROACH = 0.05; /* ignore approach speeds slower than this (m/s); that's just sensor noise */

        /* Says yes if the object in front of the claw will be in the claw by the time it
           finishes closing: either it's already close enough, or it's coming in fast enough
           to get there in time. Says no if the sensor sees nothing or the reading is bad. */
        auto shouldClose = [&]() {
            int dist = clawSensor.get_distance();  
            if (dist <= 0 || dist >= 9999) return false;
            if (dist <= GRAB_DIST_MM) return true;
            if (dist > PREDICT_MAX_MM) return false;
            double approach =  clawSensor.get_object_velocity(); 
            if (approach == PROS_ERR_F || !std::isfinite(approach)) return false;
            if (approach < MIN_APPROACH) return false;
            return (dist - GRAB_DIST_MM) / approach < CLAW_CLOSE_MS;
        };

        static std::atomic<uint32_t> l1Job{0};

        /* Closes the claw, then (in the background) waits for it to finish closing and
           raises the lift GRAB_LIFT_IN inches. */
        auto grab = []() {
            clawBool = true;
            claw.set_value(clawBool);
            uint32_t job = ++l1Job;
            L1Bool = true;
            pros::Task liftTask([job]() {
                pros::delay((uint32_t)CLAW_CLOSE_MS);
                if (l1Job == job) moveCascadeTo(GRAB_LIFT_IN, 2000, false);
                if (l1Job == job) L1Bool = false;
            });
        };

        /* Opens the claw, then (in the background) sends the lift to the bottom. */
        auto release = []() {
            clawBool = false;
            claw.set_value(clawBool);
            uint32_t job = ++l1Job;
            L1Bool = true;
            pros::Task dropTask([job]() {
                moveCascadeTo(0, 2000, false);
                if (l1Job == job) L1Bool = false;
            });
        };

        bool wasPressed = false;
        bool grabbedThisPress = false; 
        bool lowering = false;     

        while (true) {
            bool pressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
            bool justPressed  = pressed && !wasPressed;
            bool justReleased = !pressed && wasPressed;
            wasPressed = pressed;

            if (justPressed) {
                grabbedThisPress = false;
                lowering = clawBool;
                if (lowering) {
                    ++l1Job;
                    stopCascadeMove();
                }
            }

            if (lowering) {
                if (pressed) {
                    L1Bool = true;
                    if (getCascadeInches() > 0.011){
                        cascade.move(cascadeDownSpeed());
                        toggleMotor.move(-cascadeDownSpeed()); /* opposite sign of cascade, like B/R2/runCascadeMove */
                    } 
                    else cascadeIdle();
                } else if (justReleased) {
                    release();
                    lowering = false;
                }
            } else if (!clawBool) {
                if (pressed && !grabbedThisPress && shouldClose()) {
                    grab();
                    grabbedThisPress = true;
                } else if (justReleased && !grabbedThisPress) {
                    grab();
                }
            }

            pros::delay(10);
        }
    });
}
/* Runs the toggle by hand while the driver holds the Down button. While it's held, the automatic
   color sorter backs off. When the button is let go, the toggle stops and the sorter takes over again. */
void manualToggle() {
    static bool manual = false;
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
        manual = true;
        autoToggleEnabled = false;
        toggleMotor.move(100);
        // gaveUp=true;
    } else if (manual) {
        manual = false;
        toggleMotor.brake();
        autoToggleEnabled = true;
    }
}


bool autoToggleEnabled = true;


/* Color sorter settings. The sorter spins the toggle until our color faces the sensor, then stops and holds.
   "trv" on brain line 2 shows how many degrees the toggle kept rolling after it saw our color
   (because the sensor is a little slow and braking takes time). If it keeps stopping past our
   color, lower kSearchSpeedFrac. */
constexpr double kSearchSpeedFrac = 0.8; /* how fast it spins while looking, as a share of top speed. Lower = stops more exactly */
constexpr uint32_t kMaxSpinMs = 5000;    /* give up on a piece after this long (stuck, or no color seen) */
constexpr uint32_t kWrongMs = 150;       /* after stopping, sort again if it reads "not ours" for this long (someone turned it) */
double toggleLastTravel = 0;

/* True if the color sensor's color reading counts as red. */
static bool hueIsRed(double hue) { return hue > 350 || hue < 35; }
/* True if the color sensor's color reading counts as blue. */
static bool hueIsBlue(double hue) { return hue > 100 && hue < 240; }

/* Gives back the toggle motor's top speed (rpm), based on which gear cartridge is in it. */
static int toggleMaxRpm() {
    switch (toggleMotor.get_gearing()) {
        case pros::v5::MotorGears::red: return 100;
        case pros::v5::MotorGears::blue: return 600;
        default: return 200;
    }
}

constexpr int kObjectProx = 100; /* closeness reading above this = something is in front of the sensor */
/* True if something is in front of the toggle's color sensor and it shows our alliance color.
   Used by toggleAuto() in autons.cpp, so it sorts with the same colors as the sorter below. */
bool toggleSeesOurs() {
    if (toggleSensor.get_proximity() <= kObjectProx) return false;
    double hue = toggleSensor.get_hue();
    return isRed ? hueIsRed(hue) : hueIsBlue(hue);
}
/* Gives back how fast (rpm) the toggle spins while looking for our color. */
int toggleSearchRpm() { return (int)(toggleMaxRpm() * kSearchSpeedFrac); }

/* Starts the automatic color sorter in the background. It waits until the auton is picked, then
   checks the toggle's color sensor 100 times a second:
   - Pressing X on the controller switches our alliance color (for testing).
   - If someone is running the toggle by hand, it stays out of the way.
   - Nothing in front of the sensor: the toggle stops and the sorter starts fresh.
   - Waiting: when a piece shows up, if it's already our color it holds still. If not, it waits
     0.2 seconds and starts spinning.
   - Spinning: turns the toggle until our color is seen, then stops and holds. If it spins for
     5 seconds without finding our color, it gives up until that piece is taken away.
   - Holding: keeps watching. For the first 0.3 s it records how far the toggle rolled after
     stopping. If the other alliance's color shows up, it spins again right away. If it sees
     "not ours" (no clear color, or an edge) for 150 ms, it also spins again. The short wait stops
     a shaky reading from making it twitch. */
void startAutoToggle() {
    
    pros::Task toggleTask([]() {
        enum class State { Idle, Search, Done };
        State state = State::Idle;
        uint32_t stateStart = 0;
        double stopPos = 0;
        uint32_t stopTime = 0, notOursSince = 0;
        bool gaveUp = false;
        // const int searchRpm = (int)(toggleMaxRpm() * kSearchSpeedFrac);
        const int searchRpm =127;
        while (pickingAuton) pros::delay(20);

        while (true) {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
                isRed = !isRed;
            }

            /* Back off while the driver runs the toggle by hand, or while a lift move (L1, B, R2) is driving it. */
            if (!autoToggleEnabled || L1Bool || driverLiftBool) {
                sorterHasPiece = false;
                state = State::Idle;
                gaveUp = false;
                pros::delay(10);
                continue;
            }

            bool objectPresent = toggleSensor.get_proximity() > kObjectProx;
            sorterHasPiece = objectPresent;
            double hue = toggleSensor.get_hue();
            bool seesRed = hueIsRed(hue), seesBlue = hueIsBlue(hue);
            bool seesOurs = isRed ? seesRed : seesBlue;
            bool seesOpposite = isRed ? seesBlue : seesRed;
            uint32_t now = pros::millis();

            if (!objectPresent) {
                gaveUp = false;
                if (state != State::Idle) toggleMotor.brake();
                state = State::Idle;
            }

            switch (state) {
                case State::Idle:
                    if (objectPresent && !gaveUp) {
                        if (seesOurs) {
                            toggleMotor.brake();
                        } else {
                            pros::delay(200);
                            state = State::Search;
                            stateStart = now;
                        }
                    }
                    break;

                case State::Search:
                    toggleMotor.move(searchRpm);
                    if (seesOurs) {
                        toggleMotor.brake();
                        stopPos = toggleMotor.get_position();
                        stopTime = now;
                        notOursSince = 0;
                        state = State::Done;
                    } else if (now - stateStart > kMaxSpinMs) {
                        toggleMotor.brake();
                        gaveUp = true;
                        state = State::Idle;
                    }
                    break;

                case State::Done:
                    if (now - stopTime < 300) toggleLastTravel = toggleMotor.get_position() - stopPos;
                    if (seesOurs) {
                        notOursSince = 0;
                    } else if (notOursSince == 0) {
                        notOursSince = now;
                    }
                    if (seesOpposite || (notOursSince != 0 && now - notOursSince > kWrongMs)) {
                        state = State::Search;
                        stateStart = now;
                    }
                    break;
            }

            pros::delay(10);
        }
    });
}
