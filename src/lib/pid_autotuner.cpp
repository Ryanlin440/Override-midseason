/* Automatic tuner for the controller that steers a mechanism to its target (PID).

   The controller needs three numbers (kP, kI, kD) to work well. Normally you guess and adjust
   them by hand. This file has two tools that find good starting numbers for you.

   Tool 1: the "bang-bang" test (tuneCascadePID, tuneAngularPID, tuneLateralPID).
   Instead of the normal controller, it pushes full power one way until the mechanism passes the
   target, then full power the other way until it comes back, over and over. The robot settles into
   a steady back-and-forth swing. How big the swing is and how long each swing takes tell us how
   the mechanism behaves, and a standard formula (Ziegler-Nichols) turns that into kP, kI and kD.
   This method is called the Astrom-Hagglund relay test. It is based on jackw01's
   arduino-pid-autotuner (https://github.com/jackw01/arduino-pid-autotuner,
   Copyright (c) 2016-2020 jackw01, MIT License), with some extra safety checks added.

   The result only counts if every swing looks about the same. If the swings differ by more than
   15%, it says RERUN. Try again with less power.

   Windup suggestion: after the swing test, it slowly raises the power until the mechanism just
   starts to move. That is the least power needed to beat friction. Near the target, the main push
   gets too weak to beat friction, so the slow-build-up part (kI) has to finish the job. The
   suggested windup is twice the distance from the target where that happens (with a limit).

   The numbers are in the same units LemLib uses (power -127 to 127, distance in inches or
   degrees, and they assume the controller updates every 10 ms, which LemLib and moveCascadeTo() do).

   Tool 2: the turn tuner (autoTuneAngular), further down. It tunes the way a person would by hand.

   How to use: call one of these from driver control before its main loop. It runs until done
   (or until you press B), then shows kP, kI, kD and windup on brain screen lines 5-7 and prints
   them to the computer. Treat every result as a starting point and fine-tune by hand. */

#include "main.h"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "robot.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <new>

namespace {

/* ---------- the bang-bang swing test ---------- */

constexpr int LOOP_MS = 10; /* how often the controller updates, in ms. Must match LemLib and moveCascadeTo() (10 ms) */
constexpr float MAX_SPREAD = 0.15f; /* if swings differ by more than 15%, don't trust the result */

/* Keeps track of the back-and-forth swing test: decides which way to push each moment,
   and measures how big each swing is and how long it takes. */
class RelayTest {
  public:
    /* Sets up a test around a target, with how much power to push, a small "dead zone" around
       the target so sensor jitter doesn't flip the direction, and how many swings to run. */
    RelayTest(float target, float power, float hysteresis, int cycles)
        : target(target), power(power), hysteresis(hysteresis), cycles(cycles) {}

    /* Starts the stopwatch. Call right before the test begins. */
    void start(uint64_t us) { tOn = tOff = us; }

    /* Called every 10 ms with the latest sensor reading. Pushes forward until the reading passes
       the target, then pushes backward until it drops back below, and records the size and time
       of each full swing. The first 2 swings are skipped because the motion is still settling.
       Gives back the power to send to the motors (0 once enough swings are done). */
    float step(float input, uint64_t us) {
        if (input > hi) hi = input;
        if (input < lo) lo = input;

        if (on && input > target + hysteresis) {
            on = false;
            tOff = us;
            tHigh = tOff - tOn;
            hi = input;
        } else if (!on && input < target - hysteresis) {
            on = true;
            if (cycle >= SKIP_CYCLES && stored < MAX_STORED) {
                amplitude[stored] = (hi - lo) / 2.0f;
                period[stored] = (tHigh + (us - tOff)) * 1e-6f;
                stored++;
            }
            tOn = us;
            lo = input;
            cycle++;
        }
        if (finished()) return 0;
        return on ? power : -power;
    }

    /* True once all the swings have been run. */
    bool finished() const { return cycle >= cycles; }
    /* How many swings have been done so far. */
    int getCycle() const { return cycle; }

    /* Averages the recorded swings and works out two numbers the tuning formula needs:
       how strongly the mechanism reacts (ku) and how long one swing takes in seconds (tu).
       Also gives back how much the swings differed from each other (0.1 = 10%).
       Gives back false if the swing was too small to measure. */
    bool results(float& ku, float& tu, float& spread) const {
        if (stored < 2) return false;
        float a = 0, t = 0;
        for (int k = 0; k < stored; k++) {
            a += amplitude[k] / stored;
            t += period[k] / stored;
        }
        if (a <= hysteresis || t <= 0) return false;
        spread = 0;
        for (int k = 0; k < stored; k++) {
            spread = std::fmax(spread, std::fabs(amplitude[k] - a) / a);
            spread = std::fmax(spread, std::fabs(period[k] - t) / t);
        }
        ku = 4.0f * power / (M_PI * std::sqrt(a * a - hysteresis * hysteresis));
        tu = t;
        return true;
    }

  private:
    static constexpr int SKIP_CYCLES = 2;
    static constexpr int MAX_STORED = 16;

    const float target, power, hysteresis;
    const int cycles;

    bool on = true;
    int cycle = 0, stored = 0;
    uint64_t tOn = 0, tOff = 0, tHigh = 0;
    float hi = -1e12f, lo = 1e12f;
    float amplitude[MAX_STORED], period[MAX_STORED];
};

/* The formula that turns the swing measurements into kP, kI and kD. Pick one set of three:
     standard       0.6, 0.5, 0.125   (in use now)
     no kI          0.8, 0,   0.125   kI comes out 0, closest to a hand tune with no kI
     no overshoot   0.2, 0.5, 0.33    slowest, safest */
constexpr float RULE_KP = 0.6f;
constexpr float RULE_TI = 0.5f;
constexpr float RULE_TD = 0.125f;

/* ---------- connecting the test to the robot ---------- */

/* Finds the least power needed to get the mechanism moving (to beat friction).
   Slowly raises the power from 0, first one way and then the other, until the sensor shows it
   moved. It only counts movement in the direction it is pushing, so a lift sagging down while
   being pushed up doesn't count. The power goes up slowly so motor delay doesn't make it look
   higher than it is. Gives back the bigger of the two powers, or -1 if B was pressed or it never
   moved before reaching the max power. */
template <typename ReadFn, typename ApplyFn>
float findMinPower(float moveThreshold, float maxPower, ReadFn readInput, ApplyFn applyOutput) {
    constexpr float RAMP_STEP = 0.5f;
    float worst = 0;
    for (int dir : {1, -1}) {
        applyOutput(0);
        pros::delay(500);
        float startVal = readInput();
        float power = 0;
        uint32_t wake = pros::millis();
        while ((readInput() - startVal) * dir <= moveThreshold) {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B) || power >= maxPower) {
                applyOutput(0);
                return -1;
            }
            power += RAMP_STEP;
            applyOutput(dir * power);
            pros::Task::delay_until(&wake, LOOP_MS * 2);
        }
        applyOutput(0);
        if (power > worst) worst = power;
    }
    return worst;
}

/* Runs the whole swing test on one mechanism. It is given a way to read the sensor and a way
   to drive the motors. Runs the swings, works out kP, kI and kD, then finds the friction power to
   suggest a windup, and shows everything on the brain screen and computer.
   Stops early if B is pressed or it takes too long. Always leaves the mechanism stopped. */
template <typename ReadFn, typename ApplyFn>
void runTuner(const char* name, float target, float maxPower, int cycles, int timeoutMs, float moveThreshold,
              float hysteresis, ReadFn readInput, ApplyFn applyOutput) {
    RelayTest relay(target, maxPower, hysteresis, cycles);

    screenPrint(5, "Tuning %s  B=abort", name);
    screenPrint(6, "");
    screenPrint(7, "");

    uint32_t start = pros::millis();
    uint32_t wake = start;
    bool aborted = false;
    relay.start(pros::micros());
    while (!relay.finished()) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B) ||
            pros::millis() - start > (uint32_t)timeoutMs) {
            aborted = true;
            break;
        }
        float input = readInput();
        applyOutput(relay.step(input, pros::micros()));
        if ((pros::millis() - start) % 200 < LOOP_MS) {
            screenPrint(6, "Cycle %d/%d  in: %.2f", relay.getCycle(), cycles, input);
        }
        pros::Task::delay_until(&wake, LOOP_MS);
    }
    applyOutput(0);

    if (aborted) {
        screenPrint(5, "%s tune aborted", name);
        printf("[autotune] %s aborted at cycle %d\n", name, relay.getCycle());
        return;
    }

    float ku, tu, spread;
    if (!relay.results(ku, tu, spread)) {
        screenPrint(5, "%s: swing too small", name);
        screenPrint(6, "raise the power and rerun");
        printf("[autotune] %s: swing too small to measure, raise the power\n", name);
        return;
    }
    bool consistent = spread <= MAX_SPREAD;

    const float dt = LOOP_MS / 1000.0f;
    float kp = RULE_KP * ku;
    float ki = RULE_TI > 0 ? kp * dt / (RULE_TI * tu) : 0;
    float kd = kp * RULE_TD * tu / dt;

    screenPrint(5, "%s: finding min power  B=skip", name);
    float minPower = findMinPower(moveThreshold, maxPower, readInput, applyOutput);
    float windup = 0;
    if (minPower > 0 && kp > 0) windup = std::fmin(2.0f * minPower / kp, 127.0f / kp);

    screenPrint(5, "%s tuned%s", name, consistent ? ":" : ": RERUN, lower power");
    screenPrint(6, "kP %.3f  kI %.5f", kp, ki);
    screenPrint(7, "kD %.3f  windup %.2f", kd, windup);
    printf("[autotune] %s: kP=%.4f kI=%.6f kD=%.4f windup=%.3f%s\n", name, kp, ki, kd, windup,
           consistent ? "" : "  <-- cycles disagreed, rerun at lower power");
}

} /* namespace */

/* Tunes the cascade lift. The lift swings up and down around targetInches, so pick a height in
   the middle of its travel where it won't hit the top or bottom. Driver buttons for the lift and
   claw are paused while it runs. Put the results in cascade_pid in src/main.cpp. */
void tuneCascadePID(float targetInches, float maxPower) {
    bool wasRunning = autonRunning;
    autonRunning = true;
    cascade.set_brake_mode(pros::MotorBrake::coast);
    runTuner("Cascade", targetInches, maxPower, 10, 15000, 0.05f, 0.05f, /* counts as moved after 0.05 in, dead zone 0.05 in */
             [] { return getCascadeInches(); },
             [](float out) { cascade.move(out); });
    cascade.set_brake_mode(pros::MotorBrake::hold);
    cascade.move_velocity(0);
    autonRunning = wasRunning;
}

/* Tunes turning in place. The robot rocks back and forth around targetDeg, starting from a
   heading of 0. Put the results in angular_controller in src/main.cpp. */
void tuneAngularPID(float targetDeg, float maxPower) {
    chassis.setPose(0, 0, 0);
    runTuner("Angular", targetDeg, maxPower, 10, 20000, 0.5f, 1.0f, /* counts as moved after 0.5 deg, dead zone 1 deg */
             [] { return chassis.getPose().theta; },
             [](float out) {
                 left_motors.move(out); /* positive power turns clockwise, so the heading goes up */
                 right_motors.move(-out);
             });
    left_motors.brake();
    right_motors.brake();
}

/* Tunes driving straight. The robot drives back and forth around a spot targetInches ahead of
   where it starts, so leave room in front and behind. Put the results in lateral_controller. */
void tuneLateralPID(float targetInches, float maxPower) {
    chassis.setPose(0, 0, 0);
    runTuner("Lateral", targetInches, maxPower, 10, 20000, 0.1f, 0.25f, /* counts as moved after 0.1 in, dead zone 0.25 in */
             [] { return chassis.getPose().y; },
             [](float out) {
                 left_motors.move(out);
                 right_motors.move(out);
             });
    left_motors.brake();
    right_motors.brake();
}

/* ---------- the turn tuner (works like tuning by hand) ----------
   Does what you would do by hand: makes real turns (90 and 180 degrees, both ways), watches how
   each one finishes, changes kP or kD a little, and keeps the change only if the turns got better.
   It starts from the numbers already in angular_controller, so it improves your current tune.
   kI and windup are left as they are. */

namespace {

constexpr float SETTLE_TOL_DEG = 1.0f;

/* Puts new kP and kD numbers into the robot's turning controller. LemLib doesn't allow changing
   them directly, so this replaces the whole turning controller with a new one.
   Only use it while the robot isn't moving (it stops any motion first). */
void installAngularGains(float kP, float kD) {
    chassis.cancelMotion();
    pros::delay(30);
    chassis.angularPID.~PID();
    new (&chassis.angularPID) lemlib::PID(kP, angular_controller.kI, kD, angular_controller.windupRange, true);
}

/* Makes one turn to targetDeg and gives it a score. Lower is better. The score adds up:
     how long it took to settle within 1 degree (in ms)
     + 40 for each degree it went past the target
     + 150 for each degree it is still off at the end
     + 30 each time it changed direction (wobbling back and forth)
   It stops watching early once the robot has stayed within 1 degree for 300 ms.
   A 180 degree turn could go either way, so it follows whichever way the robot chose.
   Small jitters under 0.15 degrees are not counted as a change of direction.
   Gives back -1 if B was pressed. */
float scoreTurn(float targetDeg, int windowMs) {
    constexpr int MAX_SAMPLES = 300;
    static float err[MAX_SAMPLES]; /* how far off the target: positive = not there yet, negative = went past */

    const float start = chassis.getPose().theta;
    float needed = std::remainder(targetDeg - start, 360.0f);
    chassis.turnToHeading(targetDeg, windowMs);               /* the turn runs in the background, so this line doesn't wait */

    int n = 0, calm = 0;
    uint32_t wake = pros::millis();
    while (n < MAX_SAMPLES && n * LOOP_MS < windowMs) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            chassis.cancelMotion();
            return -1;
        }
        float moved = chassis.getPose().theta - start;
        if (std::fabs(needed) > 170 && std::fabs(moved) > 5 && moved * needed < 0)
            needed -= std::copysign(360.0f, needed);
        err[n] = (needed - moved) * (needed < 0 ? -1.0f : 1.0f);
        calm = std::fabs(err[n]) < SETTLE_TOL_DEG ? calm + 1 : 0;
        n++;
        if (calm >= 30) break;
        pros::Task::delay_until(&wake, LOOP_MS);
    }
    chassis.cancelMotion();

    float overshoot = 0;
    int lastOutside = -1, reversals = 0, moving = 0; /* moving: 1 = heading toward the target, -1 = heading away */
    float extreme = err[0];
    for (int k = 0; k < n; k++) {
        if (-err[k] > overshoot) overshoot = -err[k];
        if (std::fabs(err[k]) > SETTLE_TOL_DEG) lastOutside = k;
        if (moving >= 0 && err[k] < extreme - (moving == 0 ? 0.15f : 0.0f)) {
            moving = 1;
            extreme = err[k];
        } else if (moving <= 0 && err[k] > extreme + (moving == 0 ? 0.15f : 0.0f)) {
            moving = -1;
            extreme = err[k];
        } else if (moving == 1 && err[k] > extreme + 0.15f) {
            reversals++;
            moving = -1;
            extreme = err[k];
        } else if (moving == -1 && err[k] < extreme - 0.15f) {
            reversals++;
            moving = 1;
            extreme = err[k];
        }
    }
    float finalErr = 0;
    int tail = n < 10 ? n : 10;
    for (int k = n - tail; k < n; k++) finalErr += std::fabs(err[k]) / tail;

    bool settled = n > 0 && lastOutside < n - 1;
    float settleMs = settled ? (lastOutside + 1) * LOOP_MS : windowMs + 500;
    return settleMs + 40.0f * overshoot + 150.0f * finalErr + 30.0f * reversals;
}

/* Tries one set of kP and kD numbers. Turns to 90, back to 0, to 180, and back to 0, and adds
   up the scores of all four turns. Lower is better. Gives back -1 if B was pressed. */
float scoreAngularGains(float kP, float kD) {
    installAngularGains(kP, kD);
    const float targets[] = {90, 0, 180, 0};
    const int windows[] = {1200, 1200, 1700, 1700};
    float total = 0;
    for (int t = 0; t < 4; t++) {
        float s = scoreTurn(targets[t], windows[t]);
        if (s < 0) return -1;
        total += s;
        pros::delay(150);
    }
    return total;
}

} /* namespace */

/* Automatically tunes turning by trying many kP and kD numbers and keeping the best.
   Changes one number at a time, a bit up or a bit down. If the turns get clearly better
   (at least 2%), it keeps the change and takes bigger steps. If not, it goes back and takes
   smaller steps. It stops when the steps get tiny or it runs out of tries.
   Needs room to spin in place. Each try takes about 5 seconds (about 2 minutes total by default).
   Press B to stop early. It keeps the best numbers found so far for the rest of this run and
   shows them on the screen so you can copy them into main.cpp. */
void autoTuneAngular(int maxTries) {
    chassis.setPose(0, 0, 0);
    float p[2] = {angular_controller.kP, angular_controller.kD};
    float step[2] = {p[0] * 0.2f, p[1] * 0.2f};
    int tries = 0;
    bool stopped = false;

    /* Tries one pair of numbers, shows it on the screen, and gives back its score. */
    auto attempt = [&](float kP, float kD) {
        screenPrint(5, "Angular tune %d/%d  B=stop", tries + 1, maxTries);
        screenPrint(6, "trying kP %.3f kD %.2f", kP, kD);
        float s = scoreAngularGains(kP, kD);
        tries++;
        if (s < 0) stopped = true;
        else printf("[steptune] try %d: kP=%.4f kD=%.3f score=%.0f\n", tries, kP, kD, s);
        return s;
    };

    float best = attempt(p[0], p[1]);
    while (!stopped && tries < maxTries && (step[0] > p[0] * 0.04f || step[1] > p[1] * 0.04f)) {
        for (int i = 0; i < 2 && !stopped && tries < maxTries; i++) {
            float old = p[i];
            bool improved = false;
            for (float dir : {1.0f, -1.0f}) {
                p[i] = old + dir * step[i];
                if (p[i] <= 0) continue;
                float s = attempt(p[0], p[1]);
                if (stopped) break;
                if (s < best * 0.98f) {
                    best = s;
                    improved = true;
                    break;
                }
                if (tries >= maxTries) break;
            }
            if (improved) step[i] *= 1.3f;
            else {
                p[i] = old;
                step[i] *= 0.6f;
            }
            screenPrint(7, "best kP %.3f kD %.2f (%.0f)", p[0], p[1], best);
        }
    }

    installAngularGains(p[0], p[1]);
    left_motors.brake();
    right_motors.brake();
    screenPrint(5, "Angular %s after %d tries", stopped ? "stopped" : "tuned", tries);
    screenPrint(6, "kP %.3f  kD %.2f", p[0], p[1]);
    screenPrint(7, "score %.0f - copy into main.cpp", best);
    printf("[steptune] Angular best: kP=%.4f kD=%.3f score=%.0f (%d tries)\n", p[0], p[1], best, tries);
}
