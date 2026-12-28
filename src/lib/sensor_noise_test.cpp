/* Distance sensor noise test: finds out how much each distance sensor's readings jump around.

   Park the robot (completely still) with the sensors facing walls and press A. It records about
   5 seconds of readings from every sensor at once. For each sensor it shows the average reading
   and how much the readings jumped around (called "sigma" on screen, in inches).

   Do this at a few distances (close ~10 in, middle ~30 in, far ~60 in), then use the numbers for
   distSigmaMin and distSigmaFrac in include/localization/robot_config.hpp. Right now the position
   tracker assumes a sensor can be off by the bigger of distSigmaMin (0.6 in) or
   distSigmaFrac (5%) of the reading.

   To run it, call sensorNoiseTest() from opcontrol(). Controller buttons:
     A   measure (keep the robot still for 5 s)
     X   forget the runs so far
     B   quit; prints every run and suggested distSigmaMin / distSigmaFrac values to the computer */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "localization/robot_config.hpp"
#include "robot.h"

namespace {

constexpr int kSampleMs = 40; /* ms between readings. Sensors update about every 33 ms, so 40 avoids counting one reading twice. */
constexpr int kSamples = 125; /* readings per run (125 x 40 ms = 5 seconds) */
constexpr int kMaxSensors = 8;
constexpr int kMaxRuns = 40;
/* Runs closer than this many inches are used to suggest distSigmaMin; farther ones suggest distSigmaFrac. */
constexpr double kCloseIn = 12;

/* Keeps a running tally of one sensor's readings during a run: how many, how many were bad,
   the average, the smallest and biggest, and how sure the sensor was on average. */
struct Stats {
    int n = 0, invalid = 0;
    double mean = 0, m2 = 0, min = 1e9, max = 0, confSum = 0;
    /* Adds one reading to the tally. Uses a standard trick (Welford's method) that updates the
       average and the jump-around amount one reading at a time, without storing every reading. */
    void add(double v, int conf) {
        n++;
        double delta = v - mean;
        mean += delta / n;
        m2 += delta * (v - mean);
        min = std::min(min, v);
        max = std::max(max, v);
        confSum += conf;
    }
    /* Gives back how much the readings jumped around, in inches (0 if there's only one reading). */
    double sigma() const { return n > 1 ? std::sqrt(m2 / (n - 1)) : 0; }
};

/* The finished results for one sensor from one measuring run. */
struct Run {
    const char* name;
    double mean, sigma, min, max, conf;
    int n, invalid;
};

/* Prints one run's results to the computer, next to how far off the position tracker
   currently assumes that sensor could be at that distance, so you can compare. */
void printRun(const Run& r, const loc::Tuning& t) {
    double assumed = std::max(t.distSigmaMin, t.distSigmaFrac * r.mean);
    std::printf("  %-6s mean %6.2f in  sigma %6.3f in (%4.2f%%)  min %6.2f  max %6.2f  conf %4.1f  n %3d  "
                "invalid %3d  | filter assumes sigma %.2f\n",
                r.name, r.mean, r.sigma, 100 * r.sigma / r.mean, r.min, r.max, r.conf, r.n, r.invalid, assumed);
}

} // namespace

/* The noise test itself (see the top of this file for how to use it).
   Waits for button presses. Each time A is pressed, it reads every sensor for about 5 seconds,
   then shows each sensor's average and jump-around amount on the brain screen, the controller
   (first three sensors, with a "!" if the average is past that sensor's max range), and the computer.
   Pressing B (even mid-measurement) quits. On quitting, it prints a summary of every run and the
   worst numbers it saw up close and far away, as suggestions for distSigmaMin / distSigmaFrac.
   While it runs, the controller stops showing the robot's position so the test can use the screen. */
void sensorNoiseTest() {
    loc::RobotConfig cfg = loc::robotConfig();
    loc::Tuning tuning;
    int count = std::min((int)cfg.sensors.size(), kMaxSensors);
    pros::Distance* devices[kMaxSensors] = {};
    for (int i = 0; i < count; i++) devices[i] = distanceSensorFor(cfg.sensors[i].name);

    Run runs[kMaxRuns];
    int runCount = 0;

    tuningToolActive = true;
    controller.clear();
    pros::delay(60);
    controller.print(0, 0, "NOISE TEST     ");
    pros::delay(60);
    controller.print(1, 0, "A measure B exit");
    screenPrint(5, "NOISE TEST: A measure, X clear, B exit");
    screenPrint(6, "keep the robot still while measuring");

    while (!controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            runCount = 0;
            std::printf("noise test: runs cleared\n");
            screenPrint(6, "runs cleared");
        }
        if (!controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            pros::delay(20);
            continue;
        }

        Stats stats[kMaxSensors];
        bool aborted = false;
        for (int k = 0; k < kSamples && !aborted; k++) {
            for (int i = 0; i < count; i++) {
                if (!devices[i]) continue;
                int mm = devices[i]->get();
                int conf = devices[i]->get_confidence();
                if (mm > 0 && mm < 9999 && mm != PROS_ERR) stats[i].add(mm / 25.4, conf);
                else stats[i].invalid++;
            }
            if (k % 10 == 0) {
                double left = (kSamples - k) * kSampleMs / 1000.0;
                controller.print(0, 0, "measuring %.1fs  ", left);
                screenPrint(6, "measuring... %.1f s left (B aborts)", left);
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) aborted = true;
            pros::delay(kSampleMs);
        }
        if (aborted) break;

        std::printf("\nnoise test run:\n");
        char sigmaLine[48] = "sigma in:", pctLine[48] = "% of dist:";
        int shown = 0;
        for (int i = 0; i < count; i++) {
            const Stats& s = stats[i];
            const char* name = cfg.sensors[i].name;
            bool usable = s.n >= 10;
            if (usable && runCount < kMaxRuns) {
                runs[runCount] = {name, s.mean, s.sigma(), s.min, s.max, s.confSum / s.n, s.n, s.invalid};
                printRun(runs[runCount], tuning);
                runCount++;
            } else if (!usable) {
                std::printf("  %-6s no reading (%d invalid)\n", name, s.invalid);
            }

            char entry[16];
            std::snprintf(entry, sizeof(entry), usable ? " %c %.3f" : " %c --", name[0], s.sigma());
            std::strncat(sigmaLine, entry, sizeof(sigmaLine) - std::strlen(sigmaLine) - 1);
            std::snprintf(entry, sizeof(entry), usable ? " %c %.2f" : " %c --", name[0], 100 * s.sigma() / s.mean);
            std::strncat(pctLine, entry, sizeof(pctLine) - std::strlen(pctLine) - 1);

            if (shown < 3) {
                pros::delay(60); /* don't remove: the controller ignores screen updates sent less than ~50 ms apart */
                bool pastRange = usable && s.mean > cfg.sensors[i].maxRange;
                if (usable) controller.print(shown, 0, "%-5.5s%5.1f s%.2f%s", name, s.mean, s.sigma(), pastRange ? "!" : " ");
                else controller.print(shown, 0, "%-5.5s no read   ", name);
                shown++;
            }
        }
        screenPrint(5, "%s", sigmaLine);
        screenPrint(6, "%s", pctLine);
    }

    std::printf("\n--- sensor noise test: %d runs ---\n", runCount);
    for (int i = 0; i < runCount; i++) printRun(runs[i], tuning);

    double worstClose = -1, worstFrac = -1;
    for (int i = 0; i < runCount; i++) {
        if (runs[i].mean <= kCloseIn) worstClose = std::max(worstClose, runs[i].sigma);
        else worstFrac = std::max(worstFrac, runs[i].sigma / runs[i].mean);
    }
    std::printf("\nnow in robot_config.hpp: distSigmaMin %.2f in, distSigmaFrac %.3f\n", tuning.distSigmaMin,
                tuning.distSigmaFrac);
    if (worstClose >= 0) std::printf("measured: worst sigma closer than %.0f in = %.3f in  -> distSigmaMin\n", kCloseIn, worstClose);
    else std::printf("measured: no runs closer than %.0f in, so nothing to say about distSigmaMin\n", kCloseIn);
    if (worstFrac >= 0) std::printf("measured: worst sigma / distance past %.0f in = %.4f  -> distSigmaFrac\n", kCloseIn, worstFrac);
    else std::printf("measured: no runs past %.0f in, so nothing to say about distSigmaFrac\n", kCloseIn);
    std::printf("These are with the robot still. Driving adds vibration, angled beams and lag, so set the\n"
                "filter's values somewhat above these (1.5-2x is a reasonable start).\n");

    screenPrint(5, "noise test done, summary in terminal");
    screenPrint(6, "");
    controller.clear();
    tuningToolActive = false;
}
