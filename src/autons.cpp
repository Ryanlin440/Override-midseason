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


// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

// Tune from 2in -4in
double heightClearance = 10;
int waitTimeClearingMatchloader = 200;

// Stack Heights
// Alliance
double justPinAlliance = 6.190 + heightClearance;
double stack1Alliance = 9.356 + heightClearance;
double stack2Alliance = 15.223 + heightClearance;
double stack3Alliance = 20.820 + heightClearance;
double stack4Alliance = 26.481 + heightClearance;
double stack5Alliance = 31.859 + heightClearance;

// Neutral
double justPinNeutral = 8.064 + heightClearance;
double stack1Neutral = 10.932 + heightClearance;
double stack2Neutral = 16.612 + heightClearance;
double stack3Neutral = 22.226 + heightClearance;
double stack4Neutral = 27.699 + heightClearance;

// Middle
double justPinMiddle = 11.753 + heightClearance;
double stack1Middle = 14.414 + heightClearance;
double stack2Middle = 20.110 + heightClearance;
double stack3Middle = 24.581 + heightClearance;
double stack4Middle = 30.453 + heightClearance;


// ---------------------------------------------------------------------------
// Helper functions for robot mechanics
// ---------------------------------------------------------------------------

// Bumped by every new cascade command. A command that sees it change stops, so a background
// lift (closeClawSearching) never fights the next openClaw()/moveCascadeTo() - newest one wins.
static std::atomic<uint32_t> cascadeOwner{0};

// ---- Homing: the rubber bands make the power-on height different every time, so drive down
// until the cascade stalls on the hard stop and zero the sensor there.
bool cascadeHomed = false;
static std::atomic<bool> cascadeHoming{false};

static void waitForCascadeHome() {
    while (cascadeHoming) pros::delay(10);
}

static void homeCascadeNow(int timeoutMs) {
    constexpr int   HOME_POWER = 127;    // down power while homing - raise if the bands stop it before the hard stop
    constexpr int   GRACE_MS = 300;     // ignore the stall check while it starts moving
    constexpr int   STALL_MS = 500;     // moved less than STALL_IN in this long = on the hard stop
    constexpr float STALL_IN = 0.05f;

    cascade.set_brake_mode(pros::MotorBrake::hold);
    uint32_t start = pros::millis();
    float startPos = getCascadeInches();
    float windowPos = startPos;       // position at the start of the current stall window
    uint32_t windowStart = start;
    bool stalled = false;
    while (pros::millis() - start < (uint32_t)timeoutMs+1000) {
        cascade.move(-HOME_POWER);
        uint32_t now = pros::millis();
        float pos = getCascadeInches();
        if (now - start < (uint32_t)GRACE_MS || std::abs(pos - windowPos) > STALL_IN) {
            windowPos = pos; // still moving: start a new window
            windowStart = now;
        } else if (now - windowStart >= (uint32_t)STALL_MS) {
            stalled = true; // on the hard stop
            break;
        }
        pros::delay(10);
    }
    float travel = startPos - getCascadeInches();
    uint32_t took = pros::millis() - start;
    // zero here either way: on a timeout it's still the best guess at the bottom
    cascade_sensor.reset_position();
    cascade.move(-CASCADE_HOLD_DOWN_POWER); // keep it down against the bands
    cascadeHomed = true;
    cascadeHoming = false;
    // what happened, on the brain: "stall" = found the hard stop. travel ~0 = it never moved.
    screenPrint(SCREEN_TOOL, "Home: %s %lums down %.2fin", stalled ? "stall" : "TIMEOUT",
                (unsigned long)took, (double)travel);
}

void homeCascade(int timeoutMs) {
    waitForCascadeHome(); // one at a time
    if (cascadeHomed) return; // already zeroed this power cycle
    cascadeHoming = true;
    ++cascadeOwner; // stop any cascade move still running
    homeCascadeNow(timeoutMs);
}

void homeCascadeAsync(int timeoutMs) {
    if (cascadeHomed || cascadeHoming) return; // already zeroed, or homing right now
    cascadeHoming = true; // set before the task starts so a moveCascadeTo() right after waits
    ++cascadeOwner; // stop any cascade move still running (done here, not in the task, so a
                    // moveCascadeTo() called right after this isn't cancelled by the homing task)
    pros::Task homeTask([timeoutMs]() { homeCascadeNow(timeoutMs); });
}

// Number of moveCascadeTo() calls still running (async ones count from the moment they're called).
static std::atomic<int> cascadeMovesRunning{0};

// The actual PID loop. `me` is the owner number claimed by the caller.
static void runCascadeMove(double targetInches, int timeoutMs, uint32_t me) {
    waitForCascadeHome(); // don't move until the sensor is zeroed
    cascade_pid.reset();
    uint32_t start = pros::millis();

    while (true) {
        if (cascadeOwner != me) return; // a newer cascade command took over

        float current_pos_inches = getCascadeInches();
        float error = targetInches - current_pos_inches;
        float output = cascade_pid.update(error);

        output = std::clamp(output, -127.0f, 127.0f);
        cascade.move(output);

        // stop when at target or the timer runs out. No homing, so the real bottom can read below 0:
        // when aimed at the bottom and already at or below the target, it's done - don't lift it back up.
        bool atBottom = targetInches <= CASCADE_HOLD_DOWN_ZONE_IN && current_pos_inches <= targetInches;
        bool atTarget = std::abs(error) < .3 || atBottom;
        if (atTarget || pros::millis() - start > (uint32_t)timeoutMs) {
            cascade.set_brake_mode(pros::MotorBrake::hold);
            // aimed at the bottom (or ended up there): keep pushing down so the bands can't lift it,
            // even if it timed out a bit above the zone
            if (targetInches <= CASCADE_HOLD_DOWN_ZONE_IN || getCascadeInches() < CASCADE_HOLD_DOWN_ZONE_IN)
                cascade.move(-CASCADE_HOLD_DOWN_POWER);
            else cascade.move_velocity(0);
            break;
        }
        pros::delay(10);
    }
}

void moveCascadeTo(double targetInches, int timeoutMs, bool async) {
    // Claim the cascade right now (not inside the task), so call order decides who wins.
    uint32_t me = ++cascadeOwner;
    ++cascadeMovesRunning;
    // targetInches+=5;//prob remov this 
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

void waitForCascade() {
    while (cascadeMovesRunning > 0) pros::delay(10);
}

void stopCascadeMove() { ++cascadeOwner; }

void openClaw(int lowerMs = 450, bool async =true) {
    waitForCascadeHome();
    waitForCascade(); // let a moveCascadeTo() that's still going reach its height before scoring
    ++cascadeOwner; // stop a background lift that's still running
    uint32_t start = pros::millis();
    while (pros::millis() - start < (uint32_t)lowerMs) {
        if (getCascadeInches() > 0.011) cascade.move(cascadeDownSpeed()); // go down
        else cascadeIdle(); // at the bottom: push down gently
        pros::delay(10);
    }
    clawBool = false;
    claw.set_value(clawBool); // open
    if(async){
        moveCascadeTo(0, 2000, true); // down to 0 in the background: returns right away so the drive starts now
    }
    else {
        moveCascadeTo(0, 2000, false); // blocks until the cascade reaches 0 (or 2000 ms)
    }
    
};

// Creeps forward until the claw sensor sees something (or timeoutMs runs out), then closes the
// claw either way and returns right away. The wait for the claw to close and the lift both run
// in a background task, so the next drive move starts immediately while the cascade goes up.
void closeClawSearching(double cascadeLift = GRAB_LIFT_IN, int liftDelayMs = 0, int timeoutMs = 500) {
    // same prediction + grab as L1Button() in main.cpp
    constexpr int    GRAB_DIST_MM = 50; // minimum dist
    constexpr double CLAW_CLOSE_MS = 40; // how long it takes to actually close
    constexpr int    PREDICT_MAX_MM = 304; // a distance close enough for readings ~ 12 inches
    constexpr double MIN_APPROACH = 0.05; // m/s, ignore noise below this

    // true if the object will be in the claw by the time the pneumatics finish closing
    auto shouldClose = [&]() {
        int dist = clawSensor.get_distance();
        if (dist <= 0 || dist >= 9999) return false;   // no object / error
        if (dist <= GRAB_DIST_MM) return true;
        if (dist > PREDICT_MAX_MM) return false;
        double approach =  clawSensor.get_object_velocity();
        if (approach == PROS_ERR_F || !std::isfinite(approach)) return false;
        if (approach < MIN_APPROACH) return false;
        return (dist - GRAB_DIST_MM) / approach < CLAW_CLOSE_MS; // ms until it reaches grab point
    };

    // let an async move before this finish first, so the creep below doesn't fight it
    chassis.waitUntilDone();

    // creep forward until the sensor says grab, or the time runs out
    uint32_t start = pros::millis();
    while (pros::millis() - start < (uint32_t)timeoutMs && !shouldClose()) {
        chassis.arcade(70, 0);
        pros::delay(10);
    }
    chassis.arcade(0, 0);

    // grab either way, so a missed sensor reading still closes the claw (true = closed)
    clawBool = true;
    claw.set_value(clawBool);
    // lift in the background so the drivetrain is free right away
    uint32_t me = ++cascadeOwner; // claim the cascade now
    pros::Task liftTask([=]() {
        pros::delay(CLAW_CLOSE_MS + liftDelayMs); // wait for the claw to close, plus any extra
        if (cascadeOwner != me) return; // something else moved the cascade during the wait
        moveCascadeTo(cascadeLift, 2000, false); // already in a task
    });
    pros::delay(150);
}

void closeClawReg(){
    clawBool = true; // true = closed
    claw.set_value(clawBool);
    moveCascadeTo(GRAB_LIFT_IN+2);
}

void toggleAuto(int timeoutMs = 1000) {
    uint32_t start = pros::millis();
    while (!toggleSeesOurs() && pros::millis() - start < (uint32_t)timeoutMs) {
        if (chassis.isInMotion()) start = pros::millis(); // still driving in: the timeout starts once we arrive
        toggleMotor.move_velocity(toggleSearchRpm());
        pros::delay(10);
    }
    toggleMotor.move_velocity(0); // brake mode HOLD keeps it there
}

// ---------------------------------------------------------------------------
// Skills Helper Functions | Repetitive motion
// ---------------------------------------------------------------------------

void movementNearSide(){
    //Setting up inital Pos
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(-63, 0, 0);

    //Toggling
    toggleAuto();
    moveCascadeTo(justPinAlliance+1, 900, true);

    // Getting to goal
    chassis.turnToPoint(-61, 0, 500);
    chassis.moveToPoint(-61, 0, 500, {.minSpeed = 127});

    // Scoring first pin
    chassis.moveToPoint(-50, -19, 1000, {}, false);
    openClaw(400);

    // Getting out of way

    chassis.turnToPoint(-60, -5, 500, {.forwards=false});
    chassis.moveToPoint(-60, -5, 500, {.forwards=false});

    // Getting in position for wall stack
    chassis.turnToPoint(-63, -12, 500);
    chassis.moveToPoint(-63, -12, 2000, {.earlyExitRange=1});

    // Getting wall stack
    chassis.swingToHeading(260, DriveSide::RIGHT, 500, {.minSpeed=90,.earlyExitRange=2}, false);
    closeClawReg();
    

    // Clearing
    chassis.turnToPoint(-51, 0, 500, {.forwards = false});
    chassis.moveToPoint(-51, 0, 500, {.forwards = false});
    moveCascadeTo(stack1Neutral+2, 1000);

    // Going to goal & scoring
    chassis.turnToPoint(-49, -20, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-49, -20, 800, {.earlyExitRange=2}, false);
    openClaw(250);
    

    // ---------- The reverse-----------

    // Getting out of way
    chassis.turnToPoint(-60, 5, 500, {.forwards=false});
    chassis.moveToPoint(-60, 5, 500, {.forwards=false});

    // Getting in position for wall stack
    chassis.turnToPoint(-63, 12, 500);
    chassis.moveToPoint(-63, 12, 2000, {.earlyExitRange=1});

    // Getting wall stack
    chassis.swingToHeading(280, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=2}, false);
    closeClawReg();
    

    // Clearing
    chassis.turnToPoint(-51, 0, 500, {.forwards = false});
    chassis.moveToPoint(-51, 0, 500, {.forwards = false});
    moveCascadeTo(stack1Neutral+2, 1000);

    // Going to goal & scoring
    chassis.turnToPoint(-49, 20, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(-49, 20, 800, {.earlyExitRange=2}, false);
    openClaw(250);

    //transition needs fixing

    // Getting out of way
    chassis.moveToPoint(-43, -8, 500, {.forwards = false});

    // Getting first pin/cup stack
    chassis.turnToPoint(-30, -18, 1000);//-30, -16 is fine at milo house
    chassis.moveToPoint(-30, -18, 1000);
    closeClawSearching(stack1Alliance);
    chassis.turnToPoint(-42, -23, 500);//-42, -25 works milo
    chassis.moveToPoint(-42, -23, 1000, {});//high is curvier
    pros::delay(400);
    openClaw(400);

    // Getting second pin/cup stack & scoring
    chassis.turnToPoint(-23, -23, 500, {.forwards = false});
    chassis.moveToPoint(-23, -23, 500, {.forwards = false});


    chassis.turnToPoint(-39, -39, 500);
    chassis.moveToPoint(-39, -39, 1000);
    closeClawSearching(stack2Alliance);
    chassis.turnToPoint(-47, -24, 500);
    pros::delay(750);
    chassis.moveToPoint(-47, -24, 1000);
    pros::delay(150);
    openClaw(400);
}

void resettingForSkillsFirstGoal(int height){
    // Resetting
    chassis.moveToPoint(-40, -58, 750, {.forwards=false});

    // Move to Matchloader
    chassis.turnToPoint(-63, -59, 750);
    chassis.moveToPoint(-63, -59, 1000, {}, false);
    closeClawReg();
    pros::delay(200);

    // Resetting #2
    chassis.moveToPoint(-47, -59, 1000, {.forwards = false});
    pros::delay(200);
    moveCascadeTo(height, 2000);
}

void skillsFirstGoal(double height){
    resettingForSkillsFirstGoal(height);

    // Scoring
    chassis.turnToPoint(-45, -30, 500);
    chassis.moveToPoint(-45, -30, 500, {}, false);
    pros::delay(500);
    openClaw(400);
}

void spinMoveToGoal(int ms = 0){
    // Spin moveeeee
    chassis.turnToPoint(-28, -48, 800);
    pros::delay(ms);
    chassis.moveToPoint(-28, -48, 750, {}, false);
    openClaw(200);
}

void spinMoveReverse(double height){
    // Get into position
    // chassis.arcade(-127, 0);
    // pros::delay(250);
    chassis.turnToPoint(-45, -58, 500, {.forwards = false});
    chassis.moveToPoint(-45, -58, 750, {.forwards=false});

    // Move to Matchloader
    chassis.turnToPoint(-63, -59, 750);
    chassis.moveToPoint(-63, -59, 750, {}, false);
    closeClawReg();
    pros::delay(150);

    // Resetting #2
    moveCascadeTo(height, 2000);
    chassis.arcade(-127, 0);
    pros::delay(400);

}

void scoreMiddle(){
    chassis.turnToPoint(-2, -2, 1000);
    chassis.moveToPoint(-2, -2, 2000, {}, false);
    openClaw();
    
}

// ---------------------------------------------------------------------------
// Autonomous routines
// ---------------------------------------------------------------------------

void NearSideAutonOneStack() {

    movementNearSide();

    // Backing up
    chassis.turnToPoint(-47, -37, 1000, {.forwards = false});
    chassis.moveToPoint(-47, -37, 1000, {.forwards = false});
   
    // Getting in position for wall stack
    chassis.turnToPoint(-57, -28, 500);
    chassis.moveToPoint(-57, -28, 2000, {.earlyExitRange=6});

    // Getting wall stack
    chassis.swingToHeading(260, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=5}, false);
    closeClawReg();

    chassis.moveToPoint(-56, -34, 1000, {.forwards = false});
    moveCascadeTo(stack3Alliance, 2000);

    chassis.turnToPoint(-50, -26, 500);
    chassis.moveToPoint(-50, -26, 500, {}, false);
    openClaw(250);
}

void movementFarSide (){
    //Setting up inital Pos
    clawBool=true;
    claw.set_value(clawBool);
    chassis.setPose(0, -63, 0);

    //Toggling
    toggleAuto();
    moveCascadeTo(justPinAlliance+1, 900, true);

    // Getting to goal
    chassis.turnToPoint(0, -59, 500);
    chassis.moveToPoint(0, -59, 500, {.minSpeed = 127});

    // Scoring first pin
    chassis.moveToPoint(-19, -50, 1000, {}, false);
    openClaw(400);

    // Getting out of way
    // chassis.arcade(-127,0);
    // pros::delay(200);
    chassis.turnToPoint(-5, -47, 500, {.forwards=false});
    chassis.moveToPoint(-5, -47, 500, {.forwards=false});

    // Getting in position for wall stack
    chassis.turnToPoint(-19.5, -61, 500);
    chassis.moveToPoint(-19.5, -61, 2000, {.earlyExitRange=1});

    // Getting wall stack
    chassis.swingToHeading(190, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();
    

    // Clearing
    chassis.turnToPoint(0, -51, 500, {.forwards = false});
    chassis.moveToPoint(0, -51, 500, {.forwards = false});
    moveCascadeTo(stack1Neutral+2, 1000);

    // Going to goal & scoring
    chassis.turnToPoint(20, -53, 500, {.minSpeed=100,.earlyExitRange=3});
    chassis.moveToPoint(20, -48, 800, {.earlyExitRange=2}, false);
    openClaw(250);
    

    // ---------- The reverse-----------

    chassis.arcade(-127,0);
    pros::delay(200);


    // Getting in position for wall stack
    chassis.turnToPoint(20, -59, 500);
    chassis.moveToPoint(20, -59, 2000, {.earlyExitRange = 1});

    // Getting wall stack
    chassis.swingToHeading(170, DriveSide::RIGHT, 700, {.minSpeed=90,.earlyExitRange=4}, false);
    closeClawReg();

    // Clearing
    chassis.turnToPoint(0, -51, 500, {.forwards = false});
    chassis.moveToPoint(0, -51, 500, {.forwards = false});
    moveCascadeTo(stack1Alliance, 1000);

    // Going to goal & scoring
    chassis.turnToPoint(-21, -47, 500);
    chassis.moveToPoint(-21, -47, 1000, {}, false);
    openClaw(400);
    return;
    // Clearing for middle stack
    chassis.moveToPoint(-9, -47, 500, {.forwards = false});
}
void FarSideAutonAWP() {

    movementFarSide();
    return;
    // Grabbing middle stack
    chassis.turnToPoint(-21, -27, 500);
    chassis.moveToPoint(-21, -27, 500, {.earlyExitRange=1});
    closeClawSearching(stack1Neutral);
    moveCascadeTo(stack2Alliance);
    chassis.turnToPoint(-24, -41, 500);
    pros::delay(200);
    chassis.moveToPoint(-24, -41, 1000);
    openClaw(200);
    pros::delay(100);

    chassis.arcade(-127,0);
    pros::delay(10);
    return;
    chassis.turnToPoint(-38, -39, 500);
    chassis.moveToPoint(-38, -39, 1000);
    closeClawSearching(stack2Alliance);
    chassis.turnToPoint(-30, -47, 500);
    pros::delay(500);
    chassis.moveToPoint(-30, -47, 1000);
    pros::delay(200);
    openClaw(400);

}
void FarSideAutonNoDiagonal(){//go for far wall
    movementFarSide();

    // going to far wall stack
    chassis.turnToPoint(-58, 17, 500);
    chassis.moveToPoint(-58, 17, 2500);

    // Getting wall stack
    chassis.swingToHeading(300, DriveSide::LEFT, 500, {.minSpeed=90,.earlyExitRange=5}, false);
    closeClawReg();

    chassis.turnToPoint(-50, 9, 500);
    moveCascadeTo(stack1Neutral);
    chassis.moveToPoint(-50, 9, 500);

    // Going to last goal
    chassis.turnToPoint(-45, 18, 500);
    chassis.moveToPoint(-45, 18, 2000, {.earlyExitRange=2}, false);
    openClaw(400);


    // Toggling
    // chassis.swingToHeading(90, DriveSide::LEFT, 300, {.maxSpeed=127});
    chassis.arcade(-127,0);
    pros::delay(120);
    return;
    chassis.moveToPoint(-70, 0, 1000, {.forwards = false, .minSpeed = 127});
    toggleAuto(1000);
    // pros::delay(450);
    // Moving away from toggle
    chassis.arcade(127,0);
    pros::delay(100);
    chassis.arcade(0,0);

}

void SkillsAuton() {
    // /*
    isRed=true;
    movementNearSide();
    // Loop #1 on near side Alliance goal, stack #1
    skillsFirstGoal(stack3Alliance);

    // Loop #2 on near side Alliance goal, stack #2
    skillsFirstGoal(stack4Alliance);

    // This grabs from matchloader only the pin, ends at the middle point, stack #3
    resettingForSkillsFirstGoal(justPinAlliance);

    // Loop #1 on far side Alliance goal
        //Spin move, ends at the goal
        spinMoveToGoal(true);

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack1Alliance);


    // Loop #2 on far side Alliance goal, stack #4
        //Spin move, ends at the goal
        spinMoveToGoal(150);

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack2Alliance);


    // Loop #3 on far side Alliance goal, stack #5
        //Spin move, ends at the goal
        spinMoveToGoal(350);

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(stack3Alliance);

    // Loop #4 on far side Alliance goal, stack #6.
        //Spin move, ends at the goal
        spinMoveToGoal(1000);

        //Spin move reverse, ends at the matchloader
        spinMoveReverse(justPinMiddle);


    // Go toggle
    chassis.turnToPoint(-10, -59, 500, {.forwards = false});
    chassis.moveToPoint(-10, -59, 1000, {.forwards = false, .earlyExitRange = 5});

    // Touch the wall
    // chassis.turnToPoint(0, -75, 500, {.forwards = false, .minSpeed = 127, .earlyExitRange = 3});
    chassis.moveToPoint(0, -75, 500, {.forwards = false}, false);
    chassis.turnToPoint(20, -2, 500);
    toggleAuto();

    // Go middle
    chassis.moveToPoint(20, -2, 2000, {.minSpeed = 127});

    chassis.turnToPoint(0, 0, 1000, {.minSpeed = 127});
    chassis.moveToPoint(0, 0, 1000, {.minSpeed = 127}, false);
    openClaw();
    // return;
    // */

    //saving time delete after
    // chassis.setPose(2.41,-6.18, 270);
    chassis.turnToPoint(7, 7, 1000, {.forwards = false});
    chassis.moveToPoint(7, 7, 1000, {.forwards = false});
    // return ;
    // Grab first stack
    chassis.turnToPoint(36, 36, 1000, {}, false);
    // return;
    // return;
    // pros::delay(10000);
    // chassis.moveToPoint(23.5, 23.5, 1000, {.earlyExitRange = 10});
    closeClawSearching(stack1Middle+2, 0, 2000);

    scoreMiddle();
    return;
    chassis.moveToPoint(10, 10, 1000, {.forwards = false});

    // Grab second stack
    chassis.turnToPoint(36, 36, 1000, {}, false);
    chassis.moveToPoint(36, 36, 2000);
    // pros::delay(10000);
    closeClawSearching(stack2Middle+2);

    scoreMiddle();

    chassis.arcade(0, 0);
    pros::delay(10);
}

// ---------------------------------------------------------------------------
// Test / tuning 
// ---------------------------------------------------------------------------

void darwin_test() {
    int counter = 0;
    chassis.setPose(0, 0, 0);
    int secondVar = 0;
    while (frontSensor.get() > 500) {
        chassis.arcade(127, 0);
        counter++;
        screenPrint(5, "%d sec: %f", counter, chassis.getPose().y);
        pros::delay(100);
    }
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.arcade(0, 0);
}

void frictiontest() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.arcade(127, 0);
    pros::delay(500);
    chassis.arcade(0, 0);
    screenPrint(6, "Final Velocity: %.4f", vertical_rotation_sensor.get_velocity());
    int count = 0;
    while (vertical_rotation_sensor.get_velocity() > 1) {
        count++;
        pros::delay(50);
    }
    screenPrint(7, "Time till stop: %.4f seconds",
                     vertical_rotation_sensor.get_velocity() * 20); // 20 = 1000/50 or 1 second / milli
}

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

void tuningPID(){
    chassis.turnToHeading(90, 2000);
    pros::delay(4000);
    chassis.turnToHeading(180, 2000);
    pros::delay(4000);
    chassis.turnToHeading(270, 2000);
    pros::delay(4000);
    chassis.turnToHeading(0, 2000);

    // chassis.moveToPoint(0,12, 2000);
    // pros::delay(4000);
    // chassis.moveToPoint(0,24, 2000);
    // pros::delay(4000);
    // chassis.moveToPoint(0,48, 2000);
    // pros::delay(4000);
    // chassis.moveToPoint(0,0, 2000, {.forwards=false});


}

// IMU scale test
bool spinTestActive = false;
double spinTestRotation = 0;
double spinTestPeakRate = 0; // fastest turn rate seen since the last zero, deg/s

void spinTest() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    // Use an offset instead of tare_rotation() so LemLib's odom isn't disturbed.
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

void testing(){
    closeClawSearching(10000);

}
