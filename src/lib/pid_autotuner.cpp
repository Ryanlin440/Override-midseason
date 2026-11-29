/**
 * PID auto tuner: Astrom-Hagglund relay method.
 *
 * Based on jackw01/arduino-pid-autotuner (https://github.com/jackw01/arduino-pid-autotuner,
 * Copyright (c) 2016-2020 jackw01, MIT License), reworked to add hysteresis, a run-quality
 * check and a choice of tuning rules.
 *
 * How it works: instead of a PID, a relay drives the mechanism at +power until it passes the
 * target, then -power until it drops back below, over and over. That settles into a steady
 * swing. From the swing's size (a) and the relay power (d) you get the ultimate gain
 *     Ku = 4d / (pi * sqrt(a^2 - e^2))        e = hysteresis band
 * and the time for one full swing is the ultimate period Tu. A tuning rule turns Ku and Tu
 * into gains. The rule is the three RULE_* constants below (classic Ziegler-Nichols PID).
 *
 * The run is only trustworthy if every swing looks the same. The spread (how much swing size
 * or period varied between cycles) is printed; over 15% it says RERUN - lower the power.
 *
 * The gains come out in the same units lemlib::PID uses: output is motor power (-127..127),
 * error is in the sensor's units (inches or degrees), and kI/kD are per loop step. So they
 * only fit a PID that runs every LOOP_MS (10 ms), which is what LemLib's motion loops and
 * moveCascadeTo() use.
 *
 * Usage: call one of the tune*() routines from opcontrol() before its while loop. Each one
 * blocks until done (or B is pressed), then shows kP, kI, kD and windup on brain lines 5-7
 * and prints them to the PROS terminal. Cascade, angular and lateral all work the same way.
 *
 * Suggested windup: after the relay test, it slowly ramps power up (both directions) until the
 * mechanism just starts moving. That's the minimum power to overcome friction. The error where
 * P alone drops below that power is where P stalls and the integral has to finish the job:
 *     stall error = minPower / kP,   windup = 2 * stall error   (capped at 127 / kP)
 * Treat every result as a starting point and fine-tune by hand from there.
 */

#include "main.h"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "robot.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <new>

namespace {

// ------------------------------------------------- relay test (Astrom-Hagglund)

constexpr int LOOP_MS = 10; // LemLib motion loops and moveCascadeTo() run every 10 ms
constexpr float MAX_SPREAD = 0.15f; // cycles differing by more than this = don't trust the run

class RelayTest {
  public:
    RelayTest(float target, float power, float hysteresis, int cycles)
        : target(target), power(power), hysteresis(hysteresis), cycles(cycles) {}

    /// Call right before the loop starts, with the current time in microseconds.
    void start(uint64_t us) { tOn = tOff = us; }

    /// Run once per loop with the sensor reading. Returns the power to apply, unchanged.
    float step(float input, uint64_t us) {
        if (input > hi) hi = input;
        if (input < lo) lo = input;

        if (on && input > target + hysteresis) {
            // passed the target going up: push back down, start tracking the peak
            on = false;
            tOff = us;
            tHigh = tOff - tOn;
            hi = input;
        } else if (!on && input < target - hysteresis) {
            // back below the target: one full swing done
            on = true;
            if (cycle >= SKIP_CYCLES && stored < MAX_STORED) { // first swings are still settling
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

    bool finished() const { return cycle >= cycles; }
    int getCycle() const { return cycle; }

    /// Ku, Tu (seconds) and the worst cycle-to-cycle variation (0.1 = 10%). False if the
    /// swing was too small to measure.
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

// Tuning rule: kP = RULE_KP * Ku, Ti = RULE_TI * Tu (0 = no integral), Td = RULE_TD * Tu.
//   classic PID   0.6, 0.5, 0.125   (current)
//   PD only       0.8, 0,   0.125   kI comes out 0; closest in shape to a kI = 0 hand tune
//   no overshoot  0.2, 0.5, 0.33    slowest, safest
constexpr float RULE_KP = 0.6f;
constexpr float RULE_TI = 0.5f;
constexpr float RULE_TD = 0.125f;

// ------------------------------------------------------------ robot glue

// Slowly ramps power from 0 in both directions until the reading moves more than moveThreshold.
// Returns the bigger of the two powers (worst-case friction), or -1 if aborted (B) or it never
// moved before maxPower.
template <typename ReadFn, typename ApplyFn>
float findMinPower(float moveThreshold, float maxPower, ReadFn readInput, ApplyFn applyOutput) {
    constexpr float RAMP_STEP = 0.5f; // power added every LOOP_MS*2 - slow, so motor lag doesn't inflate it
    float worst = 0;
    for (int dir : {1, -1}) {
        applyOutput(0);
        pros::delay(500); // let it come to a full stop
        float startVal = readInput();
        float power = 0;
        uint32_t wake = pros::millis();
        // only count movement in the direction we're pushing (a lift sagging under gravity
        // while we push up shouldn't count as "it moved")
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

// Runs the relay test: readInput() gives the sensor value, applyOutput() drives the
// mechanism. Press B to abort. Always leaves the mechanism stopped.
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
        pros::Task::delay_until(&wake, LOOP_MS); // keeps the loop at exactly LOOP_MS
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

    // gains in lemlib::PID units: kI and kD are per loop step
    const float dt = LOOP_MS / 1000.0f;
    float kp = RULE_KP * ku;
    float ki = RULE_TI > 0 ? kp * dt / (RULE_TI * tu) : 0;
    float kd = kp * RULE_TD * tu / dt;

    // Measure friction to suggest a windup range (see top of file).
    screenPrint(5, "%s: finding min power  B=skip", name);
    float minPower = findMinPower(moveThreshold, maxPower, readInput, applyOutput);
    float windup = 0;
    if (minPower > 0 && kp > 0) windup = std::fmin(2.0f * minPower / kp, 127.0f / kp); // past the cap P is maxed

    screenPrint(5, "%s tuned%s", name, consistent ? ":" : ": RERUN, lower power");
    screenPrint(6, "kP %.3f  kI %.5f", kp, ki);
    screenPrint(7, "kD %.3f  windup %.2f", kd, windup);
    printf("[autotune] %s: kP=%.4f kI=%.6f kD=%.4f windup=%.3f%s\n", name, kp, ki, kd, windup,
           consistent ? "" : "  <-- cycles disagreed, rerun at lower power");
}

} // namespace

// Cascade lift. Oscillates around targetInches, so pick a height in the middle of
// its travel where swinging a bit either way won't hit the top or bottom.
// Result goes in cascade_pid (src/main.cpp).
void tuneCascadePID(float targetInches, float maxPower) {
    bool wasRunning = autonRunning;
    autonRunning = true; // keep the driver button task off the cascade/claw
    cascade.set_brake_mode(pros::MotorBrake::coast);
    runTuner("Cascade", targetInches, maxPower, 10, 15000, 0.05f, 0.05f, // moved = 0.05 in, hysteresis = 0.05 in
             [] { return getCascadeInches(); },
             [](float out) { cascade.move(out); });
    cascade.set_brake_mode(pros::MotorBrake::hold);
    cascade.move_velocity(0);
    autonRunning = wasRunning;
}

// Turning in place. Rocks back and forth around targetDeg from a 0 start heading.
// Result goes in angular_controller (src/main.cpp).
void tuneAngularPID(float targetDeg, float maxPower) {
    chassis.setPose(0, 0, 0);
    runTuner("Angular", targetDeg, maxPower, 10, 20000, 0.5f, 1.0f, // moved = 0.5 deg, hysteresis = 1 deg
             [] { return chassis.getPose().theta; },
             [](float out) {
                 left_motors.move(out); // positive = clockwise = heading goes up
                 right_motors.move(-out);
             });
    left_motors.brake();
    right_motors.brake();
}

// Driving straight. Drives back and forth around targetInches ahead of where it
// starts, so leave room in front and behind. Result goes in lateral_controller.
void tuneLateralPID(float targetInches, float maxPower) {
    chassis.setPose(0, 0, 0);
    runTuner("Lateral", targetInches, maxPower, 10, 20000, 0.1f, 0.25f, // moved = 0.1 in, hysteresis = 0.25 in
             [] { return chassis.getPose().y; },
             [](float out) {
                 left_motors.move(out);
                 right_motors.move(out);
             });
    left_motors.brake();
    right_motors.brake();
}

// ------------------------------------------------- step-response tuner (hand-tune style)
//
// Does what you do by hand: runs real chassis.turnToHeading() turns (90 and 180, both ways),
// watches how each one lands, changes kP or kD a bit, and keeps the change only if the turns
// got better. Starts from the gains in angular_controller, so it refines your current tune.
//
// Each turn is scored (lower is better):
//     settle time (ms until it stays within 1 deg)
//   + 40  per degree of overshoot
//   + 150 per degree it's still off at the end
//   + 30  per direction reversal (wobble / chatter)
// kI and the windup range are left as they are in angular_controller.

namespace {

constexpr float SETTLE_TOL_DEG = 1.0f;

// LemLib's PID gains are const, so swap the whole controller. Only call with no motion running.
void installAngularGains(float kP, float kD) {
    chassis.cancelMotion();
    pros::delay(30);
    chassis.angularPID.~PID();
    new (&chassis.angularPID) lemlib::PID(kP, angular_controller.kI, kD, angular_controller.windupRange, true);
}

// Runs one turn and returns its score, or -1 if B was pressed.
float scoreTurn(float targetDeg, int windowMs) {
    constexpr int MAX_SAMPLES = 300;
    static float err[MAX_SAMPLES]; // + = short of the target, - = past it

    const float start = chassis.getPose().theta;
    float needed = std::remainder(targetDeg - start, 360.0f); // signed degrees to travel
    chassis.turnToHeading(targetDeg, windowMs);               // async: returns right away

    int n = 0, calm = 0;
    uint32_t wake = pros::millis();
    while (n < MAX_SAMPLES && n * LOOP_MS < windowMs) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            chassis.cancelMotion();
            return -1;
        }
        float moved = chassis.getPose().theta - start;
        // a 180 can go either way round; follow whichever way LemLib picked
        if (std::fabs(needed) > 170 && std::fabs(moved) > 5 && moved * needed < 0)
            needed -= std::copysign(360.0f, needed);
        err[n] = (needed - moved) * (needed < 0 ? -1.0f : 1.0f);
        calm = std::fabs(err[n]) < SETTLE_TOL_DEG ? calm + 1 : 0;
        n++;
        if (calm >= 30) break; // inside tolerance for 300 ms: done, don't wait out the window
        pros::Task::delay_until(&wake, LOOP_MS);
    }
    chassis.cancelMotion();

    float overshoot = 0;
    int lastOutside = -1, reversals = 0, moving = 0; // moving: +1 toward target, -1 away
    float extreme = err[0];
    for (int k = 0; k < n; k++) {
        if (-err[k] > overshoot) overshoot = -err[k];
        if (std::fabs(err[k]) > SETTLE_TOL_DEG) lastOutside = k;
        // direction of travel with 0.15 deg of hysteresis so sensor noise isn't counted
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

// Score for one set of gains: 90 and 180 degree turns, both directions. -1 if aborted.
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

} // namespace

// Needs room to spin in place. Takes about 5 s per try, so ~2 minutes at the default.
// Press B to stop early; it keeps the best gains found so far.
void autoTuneAngular(int maxTries) {
    chassis.setPose(0, 0, 0);
    float p[2] = {angular_controller.kP, angular_controller.kD};
    float step[2] = {p[0] * 0.2f, p[1] * 0.2f};
    int tries = 0;
    bool stopped = false;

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
    // nudge one gain at a time; keep a change only if it's a clear (2%+) improvement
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

    installAngularGains(p[0], p[1]); // leave the best gains live for the rest of this run
    left_motors.brake();
    right_motors.brake();
    screenPrint(5, "Angular %s after %d tries", stopped ? "stopped" : "tuned", tries);
    screenPrint(6, "kP %.3f  kD %.2f", p[0], p[1]);
    screenPrint(7, "score %.0f - copy into main.cpp", best);
    printf("[steptune] Angular best: kP=%.4f kD=%.3f score=%.0f (%d tries)\n", p[0], p[1], best, tries);
}
