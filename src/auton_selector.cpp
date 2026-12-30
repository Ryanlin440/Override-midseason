#include "main.h"
#include "pros/llemu.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "robot.h"
#include <algorithm>
#include <cstdint>

/* Auton picker. The chosen route shows on the controller screen and the brain screen.
   Use Left/Right on the controller, or the brain's left/right screen buttons, to choose.
   Both stay matched up.
     1st X: locks in the route, then waits for the preload pin to be put in the claw and
            closes on it (pressing X again skips this wait; not done for "Driver").
     2nd X: starts the route (only when not plugged into a field or competition switch;
            on a field, the match starts it instead).
   The picker never sets where the robot is. Each route sets its own starting spot as its first line.
   To add a route: write it in autons.cpp, list it in robot.h, and add a line to the list below
   (keep "Testing" last). */

/* One route in the list: the name shown on screen and the route to run.
   No route means "go straight to driver control". */
struct AutonRoute {
    const char* name;
    void (*run)();
};

/* Every route the driver can pick from. */
AutonRoute autons[] = {
    {"Driver", nullptr},
    {"Skills Driver", skillsDriver},
    {"Skills Auton", SkillsAuton},
    {"Near 1 Stack", NearOneStack},
    {"Far 1 Stack", FarOneStack},
    {"Near 2 Stack", NearTwoStack},
    {"Far 2 Stack", FarTwoStack},
    {"Near AWP", NearAWP},
    {"Far AWP", FarAWP},
    {"Near Middle", NearWallPinsMiddleStack},
    {"Far Middle", FarWallPinsMiddleStack},
    
    {"Testing", testing},
};
constexpr int autonCount = sizeof(autons) / sizeof(autons[0]);

int selectedAuton = 0; /* which route is picked; starts on "Driver" */
bool pickingAuton = true; /* true from the moment the robot turns on, so nothing runs before a route is picked */
bool autonLocked = false; /* once true, the picked route can't be changed anymore */
bool isRed = false; /* our alliance color; the brain's middle button or controller Up switches it */

/* Gives back the word "RED" or "BLUE" for our alliance color. */
static const char* allianceName() { return isRed ? "RED" : "BLUE"; }

/* Picks the route at a spot in the list (kept inside the list) and shows it on the brain screen.
   Does nothing once the route is locked in. */
void selectAuton(int index) {
    if (autonLocked) return;
    selectedAuton = std::clamp(index, 0, autonCount - 1);
    screenPrint(SCREEN_AUTON, "Auton: %s  [%s]", autons[selectedAuton].name, allianceName());
}

/* Switches between red and blue alliance and updates the screen.
   Does nothing once the route is locked in. */
void toggleAlliance() {
    if (autonLocked) return;
    isRed = !isRed;
    selectAuton(selectedAuton);
}

/* Brain screen left button: picks the route before the current one. */
static void brainLeftButton() { selectAuton(selectedAuton - 1); }
/* Brain screen right button: picks the next route. */
static void brainRightButton() { selectAuton(selectedAuton + 1); }
/* Brain screen middle button: switches red/blue alliance. */
static void brainMiddleButton() { toggleAlliance(); }

/* Hooks up the three brain screen buttons to the picker and shows the starting choice. */
void registerBrainAutonSelector() {
    pros::lcd::register_btn0_cb(brainLeftButton);
    pros::lcd::register_btn1_cb(brainMiddleButton);
    pros::lcd::register_btn2_cb(brainRightButton);
    selectAuton(selectedAuton);
}

/* Checks the controller buttons once: Left/Right change the route, Up switches red/blue.
   Then shows the choice on controller line 2, with "R " or "B " in front of the route name.
   The controller ignores messages sent faster than about every 50 ms, so it only sends
   when something changed, plus a refresh every quarter second in case one got lost. */
static void pollControllerSelector(int& shown, uint32_t& lastPrint) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        selectAuton(selectedAuton - 1);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        selectAuton(selectedAuton + 1);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
        toggleAlliance();
    }
    int state = selectedAuton * 2 + (isRed ? 1 : 0);
    if (state != shown || pros::millis() - lastPrint > 250) {
        controller.print(2, 0, "%c %-13s", isRed ? 'R' : 'B', autons[selectedAuton].name);
        shown = state;
        lastPrint = pros::millis();
    }
}

/* The pre-match route picker, used when NOT plugged into a field. The robot waits here.
   Step 1: the driver picks a route; the first X press locks it in.
   Step 2 (real routes only): waits for the preload pin to sit steadily in front of the claw
           sensor for 0.2 s (so a hand passing by doesn't set it off), then closes the claw on it.
           X skips this and leaves the claw open.
   Step 3 (real routes only): waits for a second X press to start the route.
   If the robot gets plugged into a field or competition switch at any point, it stops waiting
   and lets the match take over. The lift is never sent to its bottom stop here: its zero is
   wherever it sat when the robot turned on. */
void autonSelector() {
    pickingAuton = true;
    pros::delay(100);

    int shown = -1;
    uint32_t lastPrint = 0;
    while (true) {
        if (pros::competition::is_connected()) {
            pickingAuton = false;
            return;
        }
        pollControllerSelector(shown, lastPrint);
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            break;
        }
        pros::delay(20);
    }

    autonLocked = true;
    AutonRoute& route = autons[selectedAuton];
    screenPrint(SCREEN_AUTON, "Auton: %s [%s] (locked)", route.name, allianceName());

    if (route.run) {
        constexpr int PIN_DIST_MM = 50; /* how close the pin must be, same as L1Button() */
        constexpr int PIN_STEADY_MS = 200; /* how long it must stay there before the claw closes */
        pros::delay(60);
        controller.print(2, 0, "Load pin X=skp");
        uint32_t seenSince = 0;
        uint32_t lastPrint = pros::millis();
        while (true) {
            if (pros::competition::is_connected()) break;
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) break;
            int dist = clawSensor.get_distance();
            bool seen = dist > 0 && dist <= PIN_DIST_MM;
            uint32_t now = pros::millis();
            if (!seen) seenSince = 0;
            else if (seenSince == 0) seenSince = now;
            else if (now - seenSince >= (uint32_t)PIN_STEADY_MS) {
                clawBool = true;
                claw.set_value(clawBool);
                break;
            }
            if (now - lastPrint > 250) {
                controller.print(2, 0, "Load pin X=skp");
                lastPrint = now;
            }
            pros::delay(10);
        }
    }

    if (route.run) {
        pros::delay(60); /* the controller ignores messages sent too close together */
        controller.print(2, 0, "X to start    ");
        uint32_t lastPrint = pros::millis();
        while (!controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            if (pros::competition::is_connected()) break;
            if (pros::millis() - lastPrint > 250) {
                controller.print(2, 0, "X to start    ");
                lastPrint = pros::millis();
            }
            pros::delay(20);
        }
    }

    pickingAuton = false;
}

/* The route picker used while the robot waits on a field before the match starts.
   Keeps checking the controller buttons forever; it is shut off automatically when the match begins. */
void competitionAutonSelector() {
    int shown = -1;
    uint32_t lastPrint = 0;
    while (true) {
        pollControllerSelector(shown, lastPrint);
        pros::delay(20);
    }
}

bool autonRunning = false;

/* Runs the picked route (if it isn't "Driver"). While it runs, autonRunning is true so the
   driver's buttons don't fight the route for the lift and claw. */
void runAuton() {
    autonRunning = true;
    if (autons[selectedAuton].run) autons[selectedAuton].run();
    autonRunning = false;
}

/* Used at the start of a real match: locks the choice so it can't change, then runs the route. */
void runSelectedAuton() {
    autonLocked = true;
    runAuton();
}
