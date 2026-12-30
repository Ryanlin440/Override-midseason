#include "lemlib/chassis/chassis.hpp"
#include "main.h"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include "robot.h"
#include "pros/llemu.hpp"
#include "pros/motors.h"
#include <algorithm>
#include <atomic>
#include <cmath>

/* ---------------------------------------------------------------------------
   Heights and settings
   --------------------------------------------------------------------------- */

/* Extra height (inches) added on top of every stack height below, so the claw clears the stack
   before dropping. An older note said to tune this between 2 and 4 inches. */
double heightClearance = 10;

/* Lift heights (inches) for scoring at each goal. "justPin" = an empty goal with just the pin,
   "stack1" = one stack already on it, and so on. */
/* Alliance goal */
double justPinAlliance = 6.190 + heightClearance;
double stack1Alliance = 9.356 + heightClearance;
double stack2Alliance = 15.223 + heightClearance;
double stack3Alliance = 20.820 + heightClearance;
double stack4Alliance = 26.481 + heightClearance;
double stack5Alliance = 31.859 + heightClearance;

/* Neutral goal */
double justPinNeutral = 8.064 + heightClearance;
double stack1Neutral = 10.932 + heightClearance;
double stack2Neutral = 16.612 + heightClearance;
double stack3Neutral = 22.226 + heightClearance;
double stack4Neutral = 27.699 + heightClearance;

/* Middle goal */
double justPinMiddle = 11.753 + heightClearance;
double stack1Middle = 14.414 + heightClearance;
double stack2Middle = 20.110 + heightClearance;
double stack3Middle = 24.581 + heightClearance;
double stack4Middle = 30.453 + heightClearance;

/* ---------------------------------------------------------------------------
   Helpers for the lift (cascade), claw and toggle
   --------------------------------------------------------------------------- */

/* A ticket number for the lift. Every new lift command takes a new number. A lift move that
   sees the number change stops, so two lift commands never fight each other. The newest one wins. */
static std::atomic<uint32_t> cascadeOwner{0};

/* Homing (finding the bottom): the rubber bands make the lift sit at a different height every
   time the robot turns on. So we drive it down until it stops against the bottom, and call that 0.
   cascadeHomed = already done since power on. cascadeHoming = doing it right now. */
bool cascadeHomed = false;
static std::atomic<bool> cascadeHoming{false};

/* Waits until the lift has finished finding the bottom, if it is doing that right now. */
static void waitForCascadeHome() {
    while (cascadeHoming) pros::delay(10);
}

/* Finds the bottom of the lift. Drives it down at full power until it stops moving (moves less
   than 0.05 inches in half a second), ignoring the first 0.3 seconds while it gets going. Gives up
   after the time limit plus 1 extra second. Either way it calls that spot 0, since it's the best
   guess at the bottom. Then it keeps pushing down gently so the rubber bands can't lift it, and
   shows on the brain screen what happened: "stall" means it found the bottom, "TIMEOUT" means
   it ran out of time, and the distance shows how far it moved (about 0 = it never moved). */
static void homeCascadeNow(int timeoutMs) {
    constexpr int   HOME_POWER = 127;    /* power going down. Raise it if the bands stop the lift before the bottom */
    constexpr int   GRACE_MS = 300;
    constexpr int   STALL_MS = 500;
    constexpr float STALL_IN = 0.05f;

    cascade.set_brake_mode(pros::MotorBrake::hold);
    uint32_t start = pros::millis();
    float startPos = getCascadeInches();
    float windowPos = startPos;
    uint32_t windowStart = start;
    bool stalled = false;
    while (pros::millis() - start < (uint32_t)timeoutMs+1000) {
        cascade.move(-HOME_POWER);
        uint32_t now = pros::millis();
        float pos = getCascadeInches();
        if (now - start < (uint32_t)GRACE_MS || std::abs(pos - windowPos) > STALL_IN) {
            windowPos = pos;
            windowStart = now;
        } else if (now - windowStart >= (uint32_t)STALL_MS) {
            stalled = true;
            break;
        }
        pros::delay(10);
    }
    float travel = startPos - getCascadeInches();
    uint32_t took = pros::millis() - start;
    cascade_sensor.reset_position();
    cascade.move(-CASCADE_HOLD_DOWN_POWER);
    cascadeHomed = true;
    cascadeHoming = false;
    screenPrint(SCREEN_TOOL, "Home: %s %lums down %.2fin", stalled ? "stall" : "TIMEOUT",
                (unsigned long)took, (double)travel);
}

/* Finds the bottom of the lift and waits until it's done. Only does it once per power on.
   Stops any lift move that's still going first. */
void homeCascade(int timeoutMs) {
    waitForCascadeHome();
    if (cascadeHomed) return;
    cascadeHoming = true;
    ++cascadeOwner;
    homeCascadeNow(timeoutMs);
}

/* Same as homeCascade(), but it runs in the background so the code keeps going right away.
   Any lift move asked for right after this will wait until the bottom is found, and won't
   get cancelled by it. */
void homeCascadeAsync(int timeoutMs) {
    if (cascadeHomed || cascadeHoming) return;
    cascadeHoming = true; /* must be set here, before the background part starts, so a lift move right after this waits */
    ++cascadeOwner; /* done here, not in the background part, so a lift move right after this isn't cancelled */
    pros::Task homeTask([timeoutMs]() { homeCascadeNow(timeoutMs); });
}

/* How many lift moves are still going (background ones count from the moment they're asked for). */
static std::atomic<int> cascadeMovesRunning{0};

/* Does the actual lift move. Waits until the bottom has been found, then every 10 ms checks how
   far the lift is from the target height and sets the motor power to close the gap. Stops if a
   newer lift command takes over. Finishes when it's within 0.3 inches, or the time runs out.
   If it is aimed at the bottom and is already at or below the target, it counts as done, so it
   won't lift itself back up. When aimed at the bottom (or it ended up near the bottom), it keeps
   pushing down gently so the rubber bands can't pull it up. Otherwise it holds still. */
static void runCascadeMove(double targetInches, int timeoutMs, uint32_t me) {
    waitForCascadeHome();
    cascade_pid.reset();
    uint32_t start = pros::millis();
    uint32_t stalledSince = 0; /* when the final push stopped moving the lift (0 = it's still moving) */

    while (true) {
        if (cascadeOwner != me) return;

        float current_pos_inches = getCascadeInches();
        float error = targetInches - current_pos_inches;
        float output = cascade_pid.update(error);

        output = std::clamp(output, -127.0f, 127.0f);

        /* Last stretch of a move to the bottom: the PID gets too weak here to beat the rubber
           bands, so push down at a fixed power instead. If the lift stops moving while pushing
           (it's on the hardstop but the sensor reads a bit above the target), count it as down. */
        bool toBottom = targetInches <= CASCADE_HOLD_DOWN_ZONE_IN;
        bool finalPush = toBottom && current_pos_inches < CASCADE_HOLD_DOWN_ZONE_IN
                         && current_pos_inches > targetInches;
        if (finalPush) {
            output = -CASCADE_FINAL_PUSH_POWER;
            if (std::abs(cascade.get_actual_velocity()) < 5) {
                if (stalledSince == 0) stalledSince = pros::millis();
            } else stalledSince = 0;
        } else stalledSince = 0;
        bool stalledAtBottom = stalledSince != 0 && pros::millis() - stalledSince > 150;

        cascade.move(output);
        toggleMotor.move(-output);

        bool atBottom = toBottom && (current_pos_inches <= targetInches || stalledAtBottom);
        bool atTarget = std::abs(error) < .3 || atBottom;
        if (atTarget || pros::millis() - start > (uint32_t)timeoutMs) {
            cascade.set_brake_mode(pros::MotorBrake::hold);
            toggleMotor.set_brake_mode(pros::MotorBrake::hold);
            if (targetInches <= CASCADE_HOLD_DOWN_ZONE_IN || getCascadeInches() < CASCADE_HOLD_DOWN_ZONE_IN){
                cascade.move(-CASCADE_HOLD_DOWN_POWER);
                toggleMotor.brake(); /* only the cascade holds it down; the toggle isn't spun */
            }
                
            else{
                cascade.brake();
                toggleMotor.brake();
            } 
            break;
        }
        pros::delay(10);
    }
}

/* Moves the lift to a height in inches. If async is true it happens in the background and the
   robot can drive at the same time. It takes its ticket number right away, so the order you call
   lift commands in decides which one wins. */
void moveCascadeTo(double targetInches, int timeoutMs, bool async) {
    uint32_t me = ++cascadeOwner;
    ++cascadeMovesRunning;
    if (async) {
        pros::Task moveTask([=]() {
            runCascadeMove(targetInches, timeoutMs, me);
            --cascadeMovesRunning;
        });
    } else {
        runCascadeMove(targetInches, timeoutMs, me);
        --cascadeMovesRunning;
    }
}

/* Waits until every lift move still going has finished. */
void waitForCascade() {
    while (cascadeMovesRunning > 0) pros::delay(10);
}

/* Stops any lift move that's still going. */
void stopCascadeMove() { ++cascadeOwner; }

/* Scores what the claw is holding. Waits for any lift move to reach its height first. Then lowers
   the lift for lowerMs milliseconds (pushing gently once it hits the bottom), opens the claw, and
   sends the lift back down to 0. If async is true the lift goes down in the background so the
   robot can start driving right away. If false, it waits until the lift is down (up to 2 seconds). */
void openClaw(int lowerMs = 450, bool async =true) {
    waitForCascadeHome();
    waitForCascade();
    ++cascadeOwner;
    uint32_t start = pros::millis();
    while (pros::millis() - start < (uint32_t)lowerMs) {
        if (getCascadeInches() > 0.011) cascade.move(cascadeDownSpeed());
        else cascadeIdle();
        pros::delay(10);
    }
    clawBool = false;
    claw.set_value(clawBool);
    if(async){
        moveCascadeTo(0, 2000, true);
    }
    else {
        moveCascadeTo(0, 2000, false);
    }

};

/* Grabs a stack. First waits for the robot to finish its current drive. Then creeps forward
   slowly until the claw's sensor sees a stack close enough, or the time runs out. It closes
   early if a stack is coming in fast enough that it will be in the claw by the time the claw
   finishes closing (same idea as the driver grab button in main.cpp). It closes the claw either
   way, so a missed reading still grabs. Then it lifts the stack to cascadeLift inches in the
   background, so the robot can start its next drive right away. */
void closeClawSearching(double cascadeLift = GRAB_LIFT_IN, int liftDelayMs = 0, int timeoutMs = 500) {
    constexpr int    GRAB_DIST_MM = 50; /* close right away if the stack is this close (mm) */
    constexpr double CLAW_CLOSE_MS = 70; /* how long the claw takes to close (ms) */
    constexpr int    PREDICT_MAX_MM = 304; /* only guess ahead when the stack is within about 12 inches */
    constexpr double MIN_APPROACH = 0.05; /* speeds slower than this are just sensor jitter */

    /* Says yes if the stack is already in the claw, or will be by the time the claw finishes closing. */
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

    chassis.waitUntilDone();

    uint32_t start = pros::millis();
    while (pros::millis() - start < (uint32_t)timeoutMs && !shouldClose()) {
        chassis.arcade(70, 0);
        pros::delay(10);
    }
    chassis.arcade(0, 0);

    clawBool = true;
    claw.set_value(clawBool);
    uint32_t me = ++cascadeOwner;
    pros::Task liftTask([=]() {
        pros::delay(CLAW_CLOSE_MS + liftDelayMs);
        if (cascadeOwner != me) return;
        moveCascadeTo(cascadeLift, 2000, false);
    });
    pros::delay(150);
}

/* Closes the claw right away (no searching) and lifts a little higher than a normal grab,
   in the background. */
void closeClawReg(){
    clawBool = true;
    claw.set_value(clawBool);
    moveCascadeTo(GRAB_LIFT_IN);
}

/* Spins the toggle until its color sensor shows our alliance color, or the time runs out, then
   stops it there (the motor holds it in place). The timer doesn't start until the robot has
   stopped driving, so it gets the full time once it arrives. */
void toggleAuto(int timeoutMs = 1000) {
    uint32_t start = pros::millis();
    while (!toggleSeesOurs() && pros::millis() - start < (uint32_t)timeoutMs) {
        if (chassis.isInMotion()) start = pros::millis();
        toggleMotor.move_velocity(toggleSearchRpm());
        pros::delay(10);
    }
    toggleMotor.move_velocity(0);
}

/* ---------------------------------------------------------------------------
   Pieces of the routes that get used more than once
   --------------------------------------------------------------------------- */

/* Opening movement for all autonomouses */

void wallPinMovementNearSide(bool splitStack = true){
    /* flip the toggle */
    toggleAuto();
    moveCascadeTo(justPinAlliance+1, 900, true);

    /* drive up to the goal */
    chassis.turnToPoint(-61, 0, 500);
    chassis.moveToPoint(-61, 0, 500, {.minSpeed = 127});

    /* score the first pin */
    chassis.moveToPoint(-47, -17, 1000, {}, false);
    openClaw(400);

    /* back out of the way */
    chassis.turnToPoint(-47, -10, 500, {.forwards=false});
    chassis.moveToPoint(-47, -10, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(-61, -20, 500);
    chassis.moveToPoint(-61, -20, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(260, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(-47, -10, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-47, -10, 1000, {.forwards=false});
    moveCascadeTo(stack1Alliance, 1000);

    /* drive to the goal and score */
    chassis.turnToPoint(-47, -17, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-47, -17, 1000, {}, false);
    openClaw(250);

    /* ---------- Resetting ---------- */

    /* back out of the way */
    chassis.turnToPoint(-47, 0, 500, {.forwards=false});
    chassis.moveToPoint(-47, 0, 500, {.forwards=false});

    /* ---------- now the same thing the other way ---------- */

    /* Getting in position */
    chassis.turnToPoint(-47, 10, 500, {.forwards=false});
    chassis.moveToPoint(-47, 10, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(-61, 20, 500);
    chassis.moveToPoint(-61, 20, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(280, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(-47, 10, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-47, 10, 1000, {.forwards=false});

    if(splitStack){
        moveCascadeTo(stack1Neutral, 1000);

        /* drive to the goal and score */
        chassis.turnToPoint(-47, 17, 1000);
        chassis.moveToPoint(-47, 17, 1000, {}, false);
        openClaw(250);
    }else{
        moveCascadeTo(stack2Alliance, 1000);

        chassis.turnToPoint(-47, -17, 1000);
        chassis.moveToPoint(-47, -17, 1000, {}, false);
        openClaw(400);
    }
}

void wallPinMovementFarSide(bool splitStack = true){
    /* flip the toggle */
    toggleAuto();
    moveCascadeTo(justPinAlliance+1, 900, true);

    /* drive up to the goal */
    chassis.turnToPoint(0, -61, 500);
    chassis.moveToPoint(0, -61, 500, {.minSpeed = 127});

    /* score the first pin */
    chassis.moveToPoint(-17, -47, 1000, {}, false);
    openClaw(400);

    /* back out of the way */
    chassis.turnToPoint(-10, -47, 500, {.forwards=false});
    chassis.moveToPoint(-10, -47, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(-20, -61, 500);
    chassis.moveToPoint(-20, -61, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(190, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(-10, -47, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-10, -47, 1000, {.forwards=false});
    moveCascadeTo(stack1Alliance, 1000);

    /* drive to the goal and score */
    chassis.turnToPoint(-17, -47, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-17, -47, 1000, {}, false);
    openClaw(250);

    /* ---------- Resetting ---------- */

    /* back out of the way */
    chassis.turnToPoint(0, -47, 500, {.forwards=false});
    chassis.moveToPoint(0, -47, 500, {.forwards=false});

    /* ---------- now the same thing the other way ---------- */

    /* Getting in position */
    chassis.turnToPoint(10, -47, 500, {.forwards=false});
    chassis.moveToPoint(10, -47, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(20, -61, 500);
    chassis.moveToPoint(20, -61, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(170, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(10, -47, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(10, -47, 1000, {.forwards=false});

    if(splitStack){
        moveCascadeTo(stack1Neutral, 1000);

        /* drive to the goal and score */
        chassis.turnToPoint(17, -47, 1000);
        chassis.moveToPoint(17, -47, 1000, {}, false);
        openClaw(250);
    }else{
        moveCascadeTo(stack2Alliance, 1000);

        chassis.turnToPoint(-17, -47, 1000);
        chassis.moveToPoint(-17, -47, 1000, {}, false);
        openClaw(400);
    }
}

/* Diagonal Stack Routines */

void diagonalNearSide(){
    double height = stack2Alliance;
    if(chassis.getPose().y < 0){
        height = stack3Alliance;
    }
    /* Clearing to get alligned for diagonals */
    chassis.turnToPoint(-47, 0, 500, {.forwards=false});
    chassis.moveToPoint(-47, 0, 500, {.forwards=false});

    /* grab the first stack and score it */
    chassis.turnToPoint(-30, -16, 1000); /* -30, -16 works fine on Milo's field */
    chassis.moveToPoint(-30, -16, 1000);
    closeClawSearching(height);

    if(height == stack2Alliance){
        height = stack3Alliance;
    }else{
        height = stack4Alliance;
    }

    /* going to alliance goal */
    chassis.turnToPoint(-42, -23, 500); /* -42, -23 works on Milo's field */
    chassis.moveToPoint(-42, -23, 1000);
    pros::delay(400);
    openClaw(400);

    /* Getting on diagonal to grab second stack */
    chassis.turnToPoint(-23, -23, 500, {.forwards = false});
    chassis.moveToPoint(-23, -23, 500, {.forwards = false});

    /* grab the second stack */
    chassis.turnToPoint(-39, -39, 500);
    chassis.moveToPoint(-39, -39, 1000);
    closeClawSearching(height);

    /* score the second stack */
    chassis.turnToPoint(-47, -24, 500);
    chassis.moveToPoint(-47, -24, 1000);
    pros::delay(150);
    openClaw(400);
}

void diagonalFarSide(){
    double height = stack2Alliance;
    if(chassis.getPose().x < 0){
        height = stack3Alliance;
    }
    /* Clearing to get alligned for diagonals */
    chassis.turnToPoint(0, -47, 500, {.forwards=false});
    chassis.moveToPoint(0, -47, 500, {.forwards=false});

    /* grab the first stack and score it */
    chassis.turnToPoint(-16, -30, 1000); /* -16, -30 works fine on Milo's field */
    chassis.moveToPoint(-16, -30, 1000);
    closeClawSearching(height);

    if(height == stack2Alliance){
        height = stack3Alliance;
    }else{
        height = stack4Alliance;
    }

    /* going to alliance goal */
    chassis.turnToPoint(-23, -42, 500); /* -23, -42 works on Milo's field */
    chassis.moveToPoint(-23, -42, 1000);
    pros::delay(400);
    openClaw(400);

    /* Getting on diagonal to grab second stack */
    chassis.turnToPoint(-23, -23, 500, {.forwards = false});
    chassis.moveToPoint(-23, -23, 500, {.forwards = false});

    /* grab the second stack */
    chassis.turnToPoint(-39, -39, 500);
    chassis.moveToPoint(-39, -39, 1000);
    closeClawSearching(height);

    /* score the second stack */
    chassis.turnToPoint(-24, -47, 500);
    chassis.moveToPoint(-24, -47, 1000);
    pros::delay(150);
    openClaw(400);
}

/* Grabbing middle stack */

void getMiddleStackNearSide(){
    /* Clearing to get alligned for diagonals */
    chassis.turnToPoint(-47, 0, 500, {.forwards=false});
    chassis.moveToPoint(-47, 0, 500, {.forwards=false});

    /* Grab the middle stack */
    chassis.turnToPoint(-30, 0, 1000);
    chassis.moveToPoint(-30, 0, 1000);
    closeClawSearching(stack1Middle);
}

void getMiddleStackFarSide(){
    /* Clearing to get alligned for diagonals */
    chassis.turnToPoint(0, -47, 500, {.forwards=false});
    chassis.moveToPoint(0, -47, 500, {.forwards=false});

    /* Grab the middle stack */
    chassis.turnToPoint(0, -30, 1000);
    chassis.moveToPoint(0, -30, 1000);
    closeClawSearching(stack1Middle);
}

/* Rest of AWP Route */

void middleNearSide(){
    // Grabbing middle
    getMiddleStackNearSide();

    // Get to middle by swinging so we can rotate 90 degress.
    chassis.moveToPoint(-10, -5, 1000);
    chassis.swingToHeading(0, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    chassis.moveToPoint(0, 0, 500);
    openClaw(200);

    // Get to last wall stack
    chassis.turnToPoint(10, -47, 1000, {.forwards=false});
    chassis.moveToPoint(10, -47, 1000, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(20, -61, 1000);
    chassis.moveToPoint(20, -61, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(170, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(10, -47, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(10, -47, 1000, {.forwards=false});

    moveCascadeTo(stack1Neutral, 1000);

    /* drive to the goal and score */
    chassis.turnToPoint(17, -47, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(17, -47, 1000, {}, false);
    openClaw(250);

    /* get to toggle */
    chassis.moveToPoint(10, -47, 1000, {.forwards=false});
    chassis.turnToPoint(0, -63, 500, {.forwards=false});
    chassis.moveToPoint(0, -63, 1000, {.forwards=false});
    toggleAuto();

    chassis.moveToPoint(0, -60, 1000);
    chassis.arcade(0, 0);
}

void middleFarSide(){
    // Grabbing middle
    getMiddleStackFarSide();

    // Get to middle by swinging so we can rotate 90 degress.
    chassis.moveToPoint(-5, -10, 1000);
    chassis.swingToHeading(90, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    chassis.moveToPoint(0, 0, 500);
    openClaw(200);

    // Get to last wall stack
    chassis.turnToPoint(-47, 10, 1000, {.forwards=false});
    chassis.moveToPoint(-47, 10, 1000, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(-61, 20, 1000);
    chassis.moveToPoint(-61, 20, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(280, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(-47, 10, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-47, 10, 1000, {.forwards=false});

    moveCascadeTo(stack1Neutral, 1000);

    /* drive to the goal and score */
    chassis.turnToPoint(-47, 17, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-47, 17, 1000, {}, false);
    openClaw(250);

    /* get to toggle */
    chassis.moveToPoint(-47, 10, 1000, {.forwards=false});
    chassis.turnToPoint(-63, 0, 500, {.forwards=false});
    chassis.moveToPoint(-63, 0, 1000, {.forwards=false});
    toggleAuto();

    chassis.moveToPoint(-60, 0, 1000);
    chassis.arcade(0, 0);
}

/* ---------------------------------------------------------------------------
   Pieces of the routes that get used more than once specifically for Skills
   --------------------------------------------------------------------------- */

/* Skills: backs away from the goal, drives to the match loader, grabs a new stack there,
   backs up and raises the lift to the given height. Ends ready to score. */
void resettingForSkillsFirstGoal(int height){
    /* back away */
    chassis.moveToPoint(-40, -58, 750, {.forwards=false});

    /* go to the match loader and grab */
    chassis.turnToPoint(-63, -58, 750);
    chassis.moveToPoint(-63, -58, 750, {}, false);
    closeClawReg();
    // pros::delay(200);

    /* back up and raise the lift */
    chassis.moveToPoint(-47, -59, 1000, {.forwards = false});
    pros::delay(200);
    moveCascadeTo(height, 2000);
}

/* Skills: one round trip on the near side alliance goal. Gets a new stack from the match loader,
   then drives to the goal and scores it at the given height. */
void skillsFirstGoal(double height){
    resettingForSkillsFirstGoal(height);

    /* score */
    chassis.turnToPoint(-45, -30, 500);
    chassis.moveToPoint(-45, -30, 500, {}, false);
    // pros::delay(500);
    openClaw(400);
}

/* Skills: turns around to face the far side alliance goal, waits ms milliseconds, drives there
   and scores. */
void spinMoveToGoal(int ms = 0){
    chassis.turnToPoint(-28, -48, 800);
    // pros::delay(ms);
    chassis.moveToPoint(-28, -48, 750, {}, false);
    openClaw(200);
}

/* Skills: backs away from the far side goal to the match loader, grabs a new stack, raises the
   lift to the given height, and backs up at full speed for 0.4 seconds. */
void spinMoveReverse(double height){
    chassis.turnToPoint(-45, -58, 500, {.forwards = false});
    chassis.moveToPoint(-45, -58, 750, {.forwards=false});

    /* go to the match loader and grab */
    chassis.turnToPoint(-63, -59, 750);
    chassis.moveToPoint(-63, -59, 750, {}, false);
    closeClawReg();
    // pros::delay(200);

    /* back up and raise the lift */
    chassis.moveToPoint(-47, -59, 1000, {.forwards = false});
    pros::delay(200);
    moveCascadeTo(height, 2000);
    // pros::delay(400);
}

/* Drives to the middle goal and scores what the claw is holding. */
void scoreMiddle(){
    chassis.turnToPoint(0, 0, 1000);
    chassis.moveToPoint(0, 0, 2000, {.earlyExitRange = 2}, false);
    openClaw();
}

/* ---------------------------------------------------------------------------
   Autonomous routes
   --------------------------------------------------------------------------- */

/* Elimination Autonomous Routes */
void NearOneStack() {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 90);
    wallPinMovementNearSide(false);
    diagonalNearSide();
}

void FarOneStack () {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(0, -63, 0);
    wallPinMovementFarSide(false);
    diagonalFarSide();
}

/* Qualification Autonomous Routes */
void NearTwoStack() {
       /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 90);
    wallPinMovementNearSide(true);
    diagonalNearSide();
}

void FarTwoStack() {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(0, -63, 0);
    wallPinMovementFarSide(true);
    diagonalFarSide();
}

/* AWP Autonomous Routes*/
void NearAWP() {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 90);
    wallPinMovementNearSide(true);
    middleNearSide();
}
    
void FarAWP() {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(0, -63, 0);
    wallPinMovementFarSide(true);
    middleFarSide();
}

/* Wall Pins + Middle Stack */

void NearWallPinsMiddleStack() {
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 90);
    wallPinMovementNearSide(true);
    getMiddleStackNearSide();

    /* Score the middle stack */
    scoreMiddle();

    /* Go to a more favroable position for Driver*/
    chassis.turnToPoint(-47, 0, 1000, {.forwards = false});
    chassis.moveToPoint(-47, 0, 1000, {.forwards = false});

    /* Turn to face the alliance goal */
    chassis.turnToPoint(-47, -22, 1000);
    chassis.arcade(0, 0);
}

void FarWallPinsMiddleStack(){
    /* starting spot */
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(0, -63, 0);
    wallPinMovementFarSide(true);
    getMiddleStackFarSide();

    /* Score the middle stack */
    scoreMiddle();

    /* Go to a more favroable position for Driver*/
    chassis.turnToPoint(0, -47, 1000, {.forwards = false});
    chassis.moveToPoint(0, -47, 1000, {.forwards = false});

    /* Turn to face the alliance goal */
    chassis.turnToPoint(-22, -47, 1000);
    chassis.arcade(0, 0);
}

/* Skills Autonomous Route */
void SkillsAuton() {
    // /*
    isRed=true;

    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 90);

    wallPinMovementNearSide();
    diagonalNearSide();

    // Loop #1 on near side Alliance goal, stack #1
    skillsFirstGoal(stack5Alliance);

    /* NEW MIDDLE STEP*/

    /* back away from goal */
    chassis.moveToPoint(-40, -58, 750, {.forwards=false});

    /* go to the match loader and grab */
    chassis.turnToPoint(-63, -58, 750);
    chassis.moveToPoint(-63, -58, 750, {}, false);
    closeClawReg();
    pros::delay(200);

    /* back up and raise the lift */
    chassis.moveToPoint(-59, -59, 1000, {.forwards = false});

    chassis.turnToPoint(0, 0, 1000);
    chassis.moveToPoint(0, 0, 2000, {}, false);
    moveCascadeTo(justPinMiddle, 1000);

    openClaw();

    chassis.moveToPoint(-33, -33, 2000, {.forwards = false});

    /* Middle step completed */

    // This grabs from matchloader only the pin, ends at the middle point, stack #2
    resettingForSkillsFirstGoal(justPinAlliance);

    // Loop #1 on far side Alliance goal
        //Spin move, ends at the goal
        spinMoveToGoal(true);

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack1Alliance);

    // Loop #2 on far side Alliance goal, stack #4
        //Spin move, ends at the goal
        spinMoveToGoal();

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack2Alliance);

    // Loop #3 on far side Alliance goal, stack #5
        //Spin move, ends at the goal
        spinMoveToGoal();

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack3Alliance);

    // Loop #4 on far side Alliance goal, stack #6
        //Spin move, ends at the goal
        spinMoveToGoal();

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack4Alliance);


    // Loop #5 on far side Alliance goal, stack #7
        //Spin move, ends at the goal
        spinMoveToGoal();

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(justPinNeutral);

    // Go toggle
    chassis.turnToPoint(-10, -59, 500, {.forwards = false});
    chassis.moveToPoint(-10, -59, 1000, {.forwards = false, .earlyExitRange = 5});

    // Touch the wall
    // chassis.turnToPoint(0, -75, 500, {.forwards = false, .minSpeed = 127, .earlyExitRange = 3});
    chassis.moveToPoint(0, -75, 500, {.forwards = false}, false);
    toggleAuto();






    /* Far Side Auton score sequence */

    /* drive up to the goal */
    chassis.turnToPoint(0, -61, 500);
    chassis.moveToPoint(0, -61, 500, {.minSpeed = 127});

    /* score the first pin */
    chassis.moveToPoint(17, -47, 1000, {}, false);
    openClaw(400);

    /* back out of the way */
    chassis.turnToPoint(10, -47, 500, {.forwards=false});
    chassis.moveToPoint(10, -47, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(20, -61, 500);
    chassis.moveToPoint(20, -61, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(170, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(10, -47, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(10, -47, 1000, {.forwards=false});
    moveCascadeTo(stack1Neutral, 1000);

    /* drive to the goal and score */
    chassis.turnToPoint(17, -47, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(17, -47, 1000, {}, false);
    openClaw(250);

    /* ---------- Resetting ---------- */

    /* back out of the way */
    chassis.turnToPoint(0, -47, 500, {.forwards=false});
    chassis.moveToPoint(0, -47, 500, {.forwards=false});

    /* ---------- now the same thing the other way ---------- */

    /* Getting in position */
    chassis.turnToPoint(-10, -47, 500, {.forwards=false});
    chassis.moveToPoint(-10, -47, 500, {.forwards=false});

    /* line up for the wall stack */
    chassis.turnToPoint(-20, -61, 500);
    chassis.moveToPoint(-20, -61, 1000, {.earlyExitRange=1});

    /* grab the wall stack */
    chassis.swingToHeading(190, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    /* back up and raise the lift */
    chassis.turnToPoint(-10, -47, 500, {.forwards=false, .minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-10, -47, 1000, {.forwards=false});

    moveCascadeTo(stack2Neutral, 1000);

    chassis.turnToPoint(17, -47, 1000);
    chassis.moveToPoint(17, -47, 1000, {}, false);
    openClaw(400);


    // Clearing
    chassis.turnToPoint(0, -47, 1000, {.forwards=false});
    chassis.moveToPoint(0, -47, 1000, {.forwards=false}, false);

    /* End of far side auton */





    // Go middle
    chassis.turnToPoint(15, 0, 500);
    chassis.moveToPoint(15, 0, 2000, {.minSpeed = 127});

    chassis.turnToPoint(23.5, 23.5, 1000);
    chassis.moveToPoint(23.5, 23.5, 1000, {.earlyExitRange=5});
    closeClawSearching(stack1Middle);

    scoreMiddle();

    chassis.turnToPoint(23.5, 23.5, 1000, {.forwards=false});
    chassis.moveToPoint(23.5, 23.5, 1000, {.forwards=false});

    chassis.turnToPoint(47, 47, 1000);
    chassis.moveToPoint(47, 47, 1000, {.earlyExitRange=5});
    closeClawSearching(stack2Middle);

    scoreMiddle();

    chassis.arcade(0, 0);
}

/* ---------------------------------------------------------------------------
   Tests and tuning
   --------------------------------------------------------------------------- */

/* Speed test. Drives forward at full power until the front distance sensor sees something closer
   than 500 mm, showing a count (it goes up every 0.1 seconds) and how far it has gone on screen.
   Then lets the robot coast to a stop. */
void darwin_test() {
    int counter = 0;
    chassis.setPose(0, 0, 0);
    while (frontSensor.get() > 500) {
        chassis.arcade(127, 0);
        counter++;
        screenPrint(5, "%d sec: %f", counter, chassis.getPose().y);
        pros::delay(100);
    }
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.arcade(0, 0);
}

/* Coasting test. Drives forward at full power for half a second, then cuts the power and lets it
   coast. Shows the speed when the power was cut, then waits until the robot has nearly stopped
   and shows a "time till stop". Note: that last number is the current speed times 20, not the
   time it actually counted, so it may not mean what the label says. */
void frictiontest() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.arcade(127, 0);
    pros::delay(500);
    chassis.arcade(0, 0);
    screenPrint(6, "Final Velocity: %.4f", vertical_rotation_sensor.get_velocity());
    while (vertical_rotation_sensor.get_velocity() > 1) {
        pros::delay(50);
    }
    screenPrint(7, "Time till stop: %.4f seconds",
                     vertical_rotation_sensor.get_velocity() * 20);
}

/* Motor power test. Up and Down on the controller change the power by 10 (from 0 to 127, starting
   at 47), and the power is shown on screen. Hold R2 to run the left drive motors at that power.
   It never ends on its own. */
void torquetest() {
    int torqueCount = 47;
    while (true) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            torqueCount += 10;
            if (torqueCount > 127) torqueCount = 127;
        } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            torqueCount -= 10;
            if (torqueCount < 0) torqueCount = 0;
        }
        screenPrint(5, "Current voltage: %d", torqueCount);
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            left_motors.move(torqueCount);
        } else {
            left_motors.move(0);
        }
    }
}

/* Turns the robot to 90, 180, 270 and back to 0 degrees, waiting 4 seconds between each, to check
   how well the turning settings work. */
void tuningPID(){
    chassis.turnToHeading(90, 2000);
    pros::delay(4000);
    chassis.turnToHeading(180, 2000);
    pros::delay(4000);
    chassis.turnToHeading(270, 2000);
    pros::delay(4000);
    chassis.turnToHeading(0, 2000);
}

/* Readings for the turning sensor (IMU) test below, shown on the screen while it runs:
   whether it's running, total degrees turned, and fastest turn speed (degrees per second). */
bool spinTestActive = false;
double spinTestRotation = 0;
double spinTestPeakRate = 0;

/* Turning sensor (IMU) accuracy test. Spin the robot with the right joystick and compare the
   degrees shown on screen to how far it really turned. A starts the count over from 0,
   B ends the test. It also tracks the fastest turn speed. It counts from where it started
   instead of resetting the sensor, so the robot's position tracking isn't thrown off. */
void spinTest() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    double start = imu.get_rotation();
    spinTestRotation = 0;
    spinTestPeakRate = 0;
    spinTestActive = true;
    while (!controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            start = imu.get_rotation();
            spinTestPeakRate = 0;
        }
        chassis.arcade(0, controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        spinTestRotation = imu.get_rotation() - start;
        double rate = std::fabs(imu.get_gyro_rate().z);
        if (std::isfinite(rate) && rate > spinTestPeakRate) spinTestPeakRate = rate;
        pros::delay(20);
    }
    chassis.arcade(0, 0);
    spinTestActive = false;
}

/* A spot for trying out new code. Right now it runs the claw search grab. Note: 10000 is passed
   as the lift height, not the time limit. */
void testing(){
    closeClawSearching(10000);
}

void skillsDriver() {
    isRed=true;
    clawBool = true;
    claw.set_value(clawBool);
    pros::Task delay([]() {
        pros::delay(1000);
        // while(!hueIsRed){
        //     pros::delay(10);
        // } 
        moveCascadeTo(GRAB_LIFT_IN+1);
    });

    
}
//static bool hueIsRed(double hue) { return hue > 350 || hue < 35; }
