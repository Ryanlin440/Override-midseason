/* Laptop tool for the position tracker (UKF), the filter that combines sensors to figure out where
   the robot is. It runs the robot's real position-tracking code (src/lib/localization) on a laptop,
   so you can test and tune it without the robot. It's not part of the robot's program (only src/
   gets put on the robot).

   Build it:   make -C tools
         (or:  clang++ -std=c++17 -O2 -I include tools/ukf_tool.cpp
                 src/lib/localization/ukf.cpp src/lib/localization/localizer.cpp -o tools/ukf_tool)

   Commands:
     ukf_tool sim    [options]           makes up realistic fake autonomous runs and compares the old
                                         settings with the new ones
     ukf_tool replay ukf_log.csv [opts]  plays a recording from the robot's SD card back through the
                                         tracker and reports how it did
     ukf_tool fit    ukf_log.csv         measures sensorLatencyMs, imuLeadMs and tracking wheel accuracy
                                         from a recording (works best on one from ukfCalibration(), and
                                         partly on any recording)
     Any recording can also be a saved PROS terminal session (`pros terminal > run.txt` while the
     robot runs ukfDumpRecording()). Only its "@L " lines are read, and it tells you if any got lost.

   Options (any command):
     --set name=value   change one setting from loc::Tuning (e.g. --set gateSigmas=4 --set useWhileMoving=0)
     --latency ms / --imu-lead ms   change the robot's timing settings (replay: what the tracker uses;
                                    sim: what the tracker guesses)
     --run N            which "# boot" section of the recording to use (default: the last one with data)
   sim only (default in brackets):
     --runs N (20)  --seed N (1)  --speed f (1.0 = full speed)  --route auto|cal
     --true-latency ms (26)  --true-imu-lead ms (4)  --true-scale f (0.01)  --slip f (4e-4)
     --imu-scale f (0.002)  --field-err in (0.25)  --blocked p (0.03)  --cone deg (12)
     --amax in/s^2 (300): how hard the robot speeds up and brakes
     --log file.csv   save the first run as a robot-style recording, to use with replay / fit
   replay only:
     --csv out.csv   save the replayed position at every step */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "localization/localizer.hpp"

using namespace loc;

/* ---------------------------------------------------------------- shared helpers */

/* Makes a lookup list from each setting's name (as typed after --set) to a small piece of code that
   changes that setting. Settings that are whole numbers get rounded down, and on/off settings are
   "on" for anything but 0. */
static std::map<std::string, std::function<void(Tuning&, double)>> tuningSetters() {
    std::map<std::string, std::function<void(Tuning&, double)>> m;
#define D(f) m[#f] = [](Tuning& t, double v) { t.f = v; };
#define I(f) m[#f] = [](Tuning& t, double v) { t.f = (int)v; };
#define B(f) m[#f] = [](Tuning& t, double v) { t.f = v != 0; };
    D(wheelVarPerInch) D(wheelVarPerInchPerAccel) D(wheelVarPerRad) D(wheelFloorSigma) D(minPositionSigma)
    D(imuVarPerRad) D(imuDriftDegPerSqrtS) B(estimateWheelScale) D(wheelScaleSigma) D(wheelScaleVarPerInch)
    D(wheelScaleBound) D(distSigmaMin) D(distSigmaFrac) D(minRange) I(minConfidence) I(reuseMs)
    D(latencySigmaMs) D(maxIncidenceDeg) D(beamHalfAngleDeg) D(angleSigmaGain) B(useWhileMoving)
    D(maxSpeedInPerS) I(settleMs) D(maxTurnRateDegPerS) D(gateSigmas) D(gateLongSigmas) D(lostNis) I(lostMs)
    I(lostMinSensors) B(lostOnLongReads) D(lostPositionInflation) D(lostHeadingInflation)
#undef D
#undef I
#undef B
    return m;
}

/* The settings the position tracker used before it was rewritten, so the simulator can compare.
   Back then it only used the walls once the robot stopped, didn't try to learn if the tracking
   wheels read long or short, assumed sensor error only depends on distance, threw out readings
   that were too long just as easily as too short, and was slow to recover when lost. */
static Tuning oldTuning() {
    Tuning t;
    t.useWhileMoving = false;
    t.estimateWheelScale = false;
    t.wheelVarPerInchPerAccel = 0;
    t.wheelVarPerRad = 0;
    t.gateLongSigmas = 3;
    t.lostMs = 1000;
    t.lostOnLongReads = false;
    t.lostPositionInflation = 25;
    t.maxTurnRateDegPerS = 30;
    t.maxIncidenceDeg = 35;
    return t;
}

/* What was typed on the command line: plain words (like a file name), --name value options,
   and every --set. */
struct Args {
    std::vector<std::string> pos;
    std::map<std::string, std::string> opt;
    std::vector<std::string> sets;
    /* Was this option typed? */
    bool has(const char* k) const { return opt.count(k) > 0; }
    /* The option's value as a number, or the default d if it wasn't typed. */
    double num(const char* k, double d) const { return has(k) ? std::atof(opt.at(k).c_str()) : d; }
    /* The option's value as text, or the default d if it wasn't typed. */
    std::string str(const char* k, const char* d) const { return has(k) ? opt.at(k) : d; }
};

/* Sorts what was typed after the command into plain words, --name value options, and --set lines.
   Every --option takes the next word as its value. */
static Args parseArgs(int argc, char** argv) {
    Args a;
    for (int i = 2; i < argc; i++) {
        std::string s = argv[i];
        if (s.rfind("--", 0) == 0) {
            std::string key = s.substr(2);
            std::string val = i + 1 < argc ? argv[i + 1] : "";
            if (key == "set") a.sets.push_back(val), i++;
            else a.opt[key] = val, i++;
        } else {
            a.pos.push_back(s);
        }
    }
    return a;
}

/* Applies every --set name=value to the settings. Prints an error and gives back false if a
   name isn't a real setting. */
static bool applySets(Tuning& t, const Args& a) {
    auto setters = tuningSetters();
    for (const std::string& s : a.sets) {
        auto eq = s.find('=');
        std::string k = s.substr(0, eq);
        if (eq == std::string::npos || !setters.count(k)) {
            std::fprintf(stderr, "unknown --set %s (use a loc::Tuning field name)\n", s.c_str());
            return false;
        }
        setters[k](t, std::atof(s.c_str() + eq + 1));
    }
    return true;
}

/* Gives back the middle value of a list (or "not a number" if the list is empty). */
static double median(std::vector<double> v) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

/* Gives back the value that p of the list is below, e.g. p = 0.95 gives the value 95% of the list
   is under. p = 1.0 gives the biggest. */
static double percentile(std::vector<double> v, double p) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, (size_t)(p * v.size()))];
}

/* ---------------------------------------------------------------- reading and writing recordings */

/* One line of a recording: the raw sensor readings at that moment, what the robot thought each
   distance sensor reading was (used, ignored, etc.), where the robot thought it was, its speed,
   and any label (like "cal_start"). */
struct LogRow {
    RawInputs in;
    std::string status[kMaxSensors];
    double x = 0, y = 0, heading = 0, speed = 0;
    std::string event;
};

/* A whole recording: the robot's settings (sensor positions, field size, timing) and every line. */
struct Log {
    RobotConfig cfg;
    std::deque<std::string> names; /* keeps the sensor names saved, since cfg only points to them */
    std::vector<LogRow> rows;
};

/* Splits one line of a spreadsheet-style (comma separated) file into its pieces. */
static std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : line) {
        if (c == ',') out.push_back(cur), cur.clear();
        else if (c != '\r') cur += c;
    }
    out.push_back(cur);
    return out;
}

/* Reads a recording file into out. Gives back false (and prints why) if it can't.
   - The file can be the SD card recording, or a saved PROS terminal session. In a terminal session,
     the recording is on lines starting with "@L ", mixed in with everything else the robot printed,
     so only those lines are used. If the recording was printed more than once (because some lines
     got lost), only the last printout is kept.
   - "# cfg" lines give the robot's settings, a "t_ms" line names the columns, and the rest are data.
   - Lines that got cut off or garbled are skipped and counted. For a terminal session, it checks
     that the number of lines matches what the robot said it sent.
   - A file can hold several runs (each starts with "# boot"). wantRun picks one; otherwise it uses
     the last one that has data. */
static bool readLog(const std::string& path, int wantRun, Log& out) {
    std::ifstream f(path);
    if (!f) {
        std::fprintf(stderr, "can't open %s\n", path.c_str());
        return false;
    }
    std::vector<std::string> lines;
    bool terminal = false;
    {
        std::string raw;
        while (std::getline(f, raw)) {
            if (!raw.empty() && raw.back() == '\r') raw.pop_back();
            std::size_t at = raw.find("@L ");
            if (at != std::string::npos) {
                std::string l = raw.substr(at + 3);
                if (!terminal || l.rfind("# ukf recording", 0) == 0) lines.clear();
                terminal = true;
                lines.push_back(l);
            } else if (!terminal) {
                lines.push_back(raw);
            }
        }
    }
    int expectRows = -1, badRows = 0;
    std::vector<Log> runs;
    std::map<std::string, int> col;
    for (const std::string& line : lines) {
        if (line.rfind("# end ", 0) == 0) {
            expectRows = std::atoi(line.c_str() + 6);
            continue;
        }
        if (line.rfind("# boot", 0) == 0) {
            runs.emplace_back();
            col.clear();
            continue;
        }
        if (runs.empty()) runs.emplace_back();
        Log& L = runs.back();
        if (line.rfind("# cfg ", 0) == 0) {
            std::istringstream ss(line.substr(6));
            std::string key;
            ss >> key;
            if (key == "field_half") ss >> L.cfg.fieldHalf;
            else if (key == "robot_size") ss >> L.cfg.robotWidth >> L.cfg.robotLength;
            else if (key == "wheels") ss >> L.cfg.odom.verticalWheelRight >> L.cfg.odom.horizontalWheelForward;
            else if (key == "timing") ss >> L.cfg.sensorLatencyMs >> L.cfg.imuLeadMs >> L.cfg.loopMs;
            else if (key == "sensor") {
                std::string name;
                DistanceSensorConfig s{};
                ss >> name >> s.right >> s.forward >> s.angleDeg >> s.maxRange;
                L.names.push_back(name);
                s.name = L.names.back().c_str();
                L.cfg.sensors.push_back(s);
            }
            continue;
        }
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> c = splitCsv(line);
        if (c[0] == "t_ms") {
            col.clear();
            for (size_t i = 0; i < c.size(); i++) col[c[i]] = (int)i;
            continue;
        }
        if (col.empty()) continue;
        if (c.size() != col.size()) {
            badRows++;
            continue;
        }
        /* Gives back the text in the column with this name on the current line, or "" if there's no such column. */
        auto get = [&](const std::string& k) -> std::string {
            auto it = col.find(k);
            return it != col.end() && it->second < (int)c.size() ? c[it->second] : "";
        };
        LogRow r;
        r.in.timeMs = (std::uint32_t)std::atol(c[0].c_str());
        r.in.verticalInches = std::atof(get("vertical_in").c_str());
        r.in.horizontalInches = std::atof(get("horizontal_in").c_str());
        r.in.imuRotationDeg = std::atof(get("imu_rot_deg").c_str());
        for (size_t i = 0; i < L.cfg.sensors.size() && i < (size_t)kMaxSensors; i++) {
            std::string n = L.cfg.sensors[i].name;
            r.in.distanceMm[i] = std::atoi(get(n + "_mm").c_str());
            r.in.confidence[i] = std::atoi(get(n + "_conf").c_str());
            r.status[i] = get(n + "_status");
        }
        r.x = std::atof(get("x").c_str());
        r.y = std::atof(get("y").c_str());
        r.heading = std::atof(get("heading").c_str());
        r.speed = std::atof(get("speed").c_str());
        r.event = get("event");
        L.rows.push_back(r);
    }
    if (terminal) {
        std::size_t got = 0;
        for (const Log& L : runs) got += L.rows.size();
        if (expectRows < 0)
            std::printf("terminal log: no '@L # end' line - the capture stopped before the dump finished?\n");
        else if ((int)got != expectRows || badRows)
            std::printf("terminal log: WARNING %d rows sent, %zu read, %d garbled - the terminal dropped some output\n",
                        expectRows, got, badRows);
        else
            std::printf("terminal log: all %d rows came through\n", expectRows);
    } else if (badRows) {
        std::printf("log: skipped %d malformed rows\n", badRows);
    }
    std::vector<int> withData;
    for (size_t i = 0; i < runs.size(); i++)
        if (!runs[i].rows.empty()) withData.push_back((int)i);
    if (withData.empty()) {
        std::fprintf(stderr, "%s: no data rows\n", path.c_str());
        return false;
    }
    int pick = wantRun >= 0 && wantRun < (int)withData.size() ? withData[wantRun] : withData.back();
    out = std::move(runs[pick]);
    for (size_t i = 0; i < out.cfg.sensors.size(); i++) out.cfg.sensors[i].name = out.names[i].c_str();
    if (out.cfg.sensors.empty()) {
        std::fprintf(stderr, "this log has no '# cfg sensor' lines (logged before this version); can't replay\n");
        return false;
    }
    std::printf("log %s: run %d of %zu, %zu rows, %.1f s, %zu sensors\n", path.c_str(),
                (int)(std::find(withData.begin(), withData.end(), pick) - withData.begin()), withData.size(),
                out.rows.size(), (out.rows.back().in.timeMs - out.rows.front().in.timeMs) / 1000.0,
                out.cfg.sensors.size());
    return true;
}

/* Writes the top of a recording file: the robot's settings and the column names. Uses the same
   layout as the robot, so replay and fit can read it. */
static void writeLogHeader(FILE* f, const RobotConfig& c) {
    std::fprintf(f, "# boot\n# cfg field_half %.4f\n# cfg robot_size %.3f %.3f\n", c.fieldHalf, c.robotWidth,
                 c.robotLength);
    std::fprintf(f, "# cfg wheels %.4f %.4f\n# cfg timing %.2f %.2f %d\n", c.odom.verticalWheelRight,
                 c.odom.horizontalWheelForward, c.sensorLatencyMs, c.imuLeadMs, c.loopMs);
    for (const auto& s : c.sensors)
        std::fprintf(f, "# cfg sensor %s %.4f %.4f %.3f %.3f\n", s.name, s.right, s.forward, s.angleDeg, s.maxRange);
    std::fprintf(f, "t_ms,vertical_in,horizontal_in,imu_rot_deg");
    for (const auto& s : c.sensors) std::fprintf(f, ",%s_mm,%s_conf,%s_status", s.name, s.name, s.name);
    std::fprintf(f, ",x,y,heading,var_x,var_y,var_heading,scale_v,scale_h,speed,event\n");
}

/* Writes one line of a recording: the raw sensor readings, what the tracker did with each distance
   reading, where it thinks the robot is, how unsure it is, its guess of the wheel accuracy, the
   speed, and any label. */
static void writeLogLine(FILE* f, const RawInputs& in, const Localizer& L, const char* event) {
    std::fprintf(f, "%u,%.4f,%.4f,%.4f", (unsigned)in.timeMs, in.verticalInches, in.horizontalInches, in.imuRotationDeg);
    for (int i = 0; i < L.sensorCount(); i++)
        std::fprintf(f, ",%d,%d,%s", in.distanceMm[i], in.confidence[i], statusName(L.report().status[i]));
    const auto& P = L.filter().covariance();
    std::fprintf(f, ",%.3f,%.3f,%.3f,%.5g,%.5g,%.5g,%.5f,%.5f,%.1f,%s\n", L.x(), L.y(), L.headingDeg(), P[0][0],
                 P[1][1], P[2][2], L.filter().scaleVertical(), L.filter().scaleHorizontal(), L.report().speedInPerS,
                 event);
}

/* ---------------------------------------------------------------- simulator */

/* The robot the simulator pretends to be. Uses the same numbers as robotConfig() in main.cpp. */
static RobotConfig simRobot() {
    RobotConfig c;
    c.fieldHalf = 140.5 / 2;
    c.robotWidth = 11.5;
    c.robotLength = 15.25;
    static const char* names[] = {"front", "right", "left"};
    c.sensors = {{names[0], -3.75, 0.4 + 1.25, 0, 36}, {names[1], 3.55, -0.5, 90, 36}, {names[2], -3.15 - 0.46, -0.5, 270, 36}};
    c.odom.verticalWheelRight = -1.55;
    c.odom.horizontalWheelForward = -6.75;
    c.sensorLatencyMs = 25;
    c.imuLeadMs = 0;
    c.loopMs = 10;
    return c;
}

/* How the pretend "real" robot is different from what the position tracker assumes. The simulator
   builds in these flaws so we can see how well the tracker handles them. */
struct Truth {
    double fieldHalfErr = 0.25;   /* the real field is this many inches bigger on each side */
    double scaleV = 0.01, scaleH = -0.008; /* how much long the tracking wheels read (0.01 = 1% long) */
    double imuScale = 0.002;      /* how much the IMU over-reads turns, after our IMU correction */
    double slipPerAccel = 4e-4;   /* how much wheel rolling is lost to skidding for each in/s^2 of speeding up past slipFreeAccel */
    double slipFreeAccel = 120;
    double wheelNoise = 0.0015;   /* random wheel error, grows with the square root of distance rolled */
    double wheelDelayMs = 6, imuDelayMs = 2; /* how late each reading arrives (here the IMU is 4 ms ahead) */
    double sensorPeriodMs = 33, sensorWindowMs = 33, sensorProcMs = 10; /* distance sensor timing; total lateness = half the window + processing */
    double sensorNoiseFrac = 0.05, sensorNoiseMin = 0.6; /* distance sensor error, from the V5 spec sheet */
    double coneHalfDeg = 12;      /* how wide the distance sensor's beam spreads, in degrees */
    double blockedProb = 0.03;    /* chance a reading is blocked by something closer than the wall */
    double vmax = 65, amax = 300;       /* top speed (in/s) and how fast it speeds up (in/s^2) */
    double wmax = 550, alphamax = 4000; /* top turning speed (deg/s) and how fast it speeds up turning (deg/s^2) */
};

/* One step of a pretend route: turn, drive, wait, or put a label in the recording. */
struct Seg {
    enum Type { Turn, Drive, Wait, Mark } type;
    double a = 0; /* Turn: heading to face (degrees); Drive: inches (+ = forward); Wait: ms; Mark: motor power for what follows (0 = no change) */
    std::string label;
};

/* Builds the pretend autonomous route, using the points from FarSideAutonNoDiagonal. For each point
   it turns to face it (or face away, for points driven to backward), drives there, labels the stop
   "stop", and waits if that point has a wait time. */
static std::vector<Seg> routeAuto(double startX, double startY, double startH) {
    struct P { double x, y; bool rev; int dwell; };
    std::vector<P> pts = {{0, -59, false, 0},    {-19, -50, false, 400}, {-5, -47, true, 0},   {-19.5, -61, false, 300},
                          {0, -51, true, 0},     {20, -48, false, 250},  {20, -59, false, 300}, {0, -51, true, 0},
                          {-21, -47, false, 400}, {-58, 17, false, 300}, {-50, 9, false, 0},    {-45, 18, false, 400}};
    std::vector<Seg> s;
    double x = startX, y = startY, h = startH;
    for (const P& p : pts) {
        double dx = p.x - x, dy = p.y - y, d = std::hypot(dx, dy);
        double head = std::fmod(std::atan2(dx, dy) * 180 / kPi + 360, 360);
        if (p.rev) head = std::fmod(head + 180, 360);
        double turn = std::remainder(head - h, 360.0);
        if (std::fabs(turn) > 1) s.push_back({Seg::Turn, h + turn});
        h += turn;
        s.push_back({Seg::Drive, p.rev ? -d : d});
        s.push_back({Seg::Mark, 0, "stop"});
        if (p.dwell) s.push_back({Seg::Wait, (double)p.dwell});
        x = p.x, y = p.y;
    }
    return s;
}

/* Builds a pretend version of ukfCalibration(): drive back and forward 20 inches, then spin two
   full turns each way and turn back to face the wall, at three powers (40%, 70%, 100%),
   with 1.5 second rests and the same labels the real one uses. */
static std::vector<Seg> routeCal(double startH) {
    std::vector<Seg> s;
    s.push_back({Seg::Mark, 0, "cal_start"});
    s.push_back({Seg::Wait, 1500});
    for (double f : {0.4, 0.7, 1.0}) {
        int p = (int)std::lround(f * 127);
        s.push_back({Seg::Mark, f, "cal_back_" + std::to_string(p)});
        s.push_back({Seg::Drive, -20});
        s.push_back({Seg::Mark, 0, "cal_settle"});
        s.push_back({Seg::Wait, 1500});
        s.push_back({Seg::Mark, f, "cal_fwd_" + std::to_string(p)});
        s.push_back({Seg::Drive, 20});
        s.push_back({Seg::Mark, 0, "cal_settle"});
        s.push_back({Seg::Wait, 1500});
    }
    for (double f : {0.4, 0.7, 1.0}) {
        int p = (int)std::lround(f * 127);
        for (int dir : {1, -1}) {
            s.push_back({Seg::Mark, f, "cal_spin_" + std::to_string(p) + (dir > 0 ? "_cw" : "_ccw")});
            s.push_back({Seg::Turn, startH + dir * 720});
            s.push_back({Seg::Mark, 0, "cal_settle"});
            s.push_back({Seg::Wait, 1500});
            s.push_back({Seg::Mark, 0.5, "cal_square"});
            s.push_back({Seg::Turn, startH});
            s.push_back({Seg::Mark, 0, "cal_settle"});
            s.push_back({Seg::Wait, 1500});
        }
    }
    s.push_back({Seg::Mark, 0, "cal_done"});
    return s;
}

/* What one pretend run measured: how far off the tracker was the whole time, how far off it was
   each time the robot stopped, how far off the heading was, how many distance readings were used or
   ignored, how often it had to recover from being lost, and its final guess of the wheel accuracy. */
struct SimResult {
    std::vector<double> posErr, headErr, arriveErr, nisUsed;
    int used = 0, gated = 0, recoveries = 0;
    double scaleV = 0, scaleH = 0;
};

/* Runs one pretend match, one millisecond at a time:
   - Moves the pretend robot along the route, speeding up and slowing down realistically.
   - Works out what the tracking wheels, IMU, and distance sensors would really read, including
     the flaws in Truth (wheel error and skidding, late readings, wide beams, blocked readings,
     a slightly bigger field).
   - Every 10 ms, feeds those readings to the real position tracker code, just like on the robot,
     and compares its answer to where the pretend robot really is.
   If logOut is given, it also saves the run as a robot-style recording. Stops when the route is done
   or after 2 minutes. */
static SimResult simulate(const RobotConfig& filterCfg, const Tuning& tuning, const Truth& T, unsigned seed,
                          double speed, const std::string& route, FILE* logOut) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> N01(0, 1);
    std::uniform_real_distribution<double> U01(0, 1);

    RobotConfig trueCfg = filterCfg;
    trueCfg.fieldHalf += T.fieldHalfErr;
    double startX, startY, startH;
    std::vector<Seg> segs;
    if (route == "cal") {
        startX = 0, startY = 60.5, startH = 0;
        segs = routeCal(startH);
    } else {
        startX = 0, startY = -63, startH = 0;
        segs = routeAuto(startX, startY, startH);
    }

    double x = startX, y = startY, th = headingToTheta(startH), thUnwrapped = th;
    double v = 0, w = 0;
    double wheelV = 0, wheelH = 0, imuDeg = 0;
    struct Hist { double wheelV, wheelH, imu, x, y, th; };
    std::vector<Hist> hist;
    double vmax = T.vmax * speed, amax = T.amax, wmax = degToRad(T.wmax) * std::max(0.3, speed),
           alphamax = degToRad(T.alphamax);

    Localizer L(filterCfg, tuning);
    L.reset(startX, startY, startH, 0.5, 0.5);
    int nS = L.sensorCount();
    BodyMount trueMounts[kMaxSensors];
    for (int i = 0; i < nS; i++)
        trueMounts[i] = mountFromRobotFrame(trueCfg.sensors[i].right, trueCfg.sensors[i].forward, trueCfg.sensors[i].angleDeg);
    double phase[kMaxSensors];
    int lastReportedMm[kMaxSensors];
    for (int i = 0; i < nS; i++) phase[i] = U01(rng) * T.sensorPeriodMs, lastReportedMm[i] = kDistanceNothing;
    int nextSampleIdx[kMaxSensors] = {};

    if (logOut) writeLogHeader(logOut, filterCfg);
    SimResult res;
    std::string pendingMark;
    size_t si = 0;
    double segTimer = 0, driveStart[2] = {0, 0}, driveDist = 0;
    bool segStarted = false;
    double prevV = 0, prevW = 0;
    int ms = 0;
    for (;; ms++) {
        bool done = false;
        while (si < segs.size()) {
            Seg& s = segs[si];
            if (s.type == Seg::Mark) {
                pendingMark = s.label;
                if (s.a > 0) {
                    vmax = T.vmax * speed * s.a;
                    wmax = degToRad(T.wmax) * speed * s.a;
                }
                if (s.label == "stop" || s.label == "cal_settle") {
                    double err = std::hypot(L.x() - x, L.y() - y);
                    if (s.label == "stop") res.arriveErr.push_back(err);
                }
                si++;
                continue;
            }
            if (!segStarted) {
                segStarted = true;
                segTimer = 0;
                driveStart[0] = x, driveStart[1] = y, driveDist = 0;
            }
            bool fin = false;
            double dt = 0.001;
            if (s.type == Seg::Wait) {
                v = w = 0;
                segTimer += 1;
                fin = segTimer >= s.a;
            } else if (s.type == Seg::Turn) {
                double goal = headingToTheta(startH) - degToRad(s.a - startH);
                double e = goal - thUnwrapped;
                double wc = (e > 0 ? 1 : -1) * std::min(wmax, std::sqrt(2 * alphamax * std::fabs(e)));
                w += std::clamp(wc - w, -alphamax * dt, alphamax * dt);
                v = 0;
                fin = std::fabs(e) < degToRad(0.3) && std::fabs(w) < degToRad(8);
                if (fin) w = 0;
            } else {
                double rem = s.a - driveDist;
                double vc = (rem > 0 ? 1 : -1) * std::min(vmax, std::sqrt(2 * amax * std::fabs(rem)));
                v += std::clamp(vc - v, -amax * dt, amax * dt);
                w = 0;
                fin = std::fabs(rem) < 0.15 && std::fabs(v) < 2;
                if (fin) v = 0;
            }
            if (fin) {
                si++;
                segStarted = false;
                continue;
            }
            break;
        }
        if (si >= segs.size()) done = true;

        double dt = 0.001;
        double a = (v - prevV) / dt, alpha = (w - prevW) / dt;
        prevV = v, prevW = w;
        double ds = v * dt, dth = w * dt;
        double c = std::cos(th + dth / 2), s = std::sin(th + dth / 2);
        x += c * ds, y += s * ds;
        th = normalizeAngle(th + dth);
        thUnwrapped += dth;
        driveDist += ds;
        double vR = trueCfg.odom.verticalWheelRight, hF = trueCfg.odom.horizontalWheelForward;
        double rollV = ds + vR * dth;
        double rollHLeft = hF * dth;
        double aV = std::fabs(a + vR * alpha), aH = std::fabs(hF * alpha);
        double slipV = std::min(0.5, T.slipPerAccel * std::max(0.0, aV - T.slipFreeAccel));
        double slipH = std::min(0.5, T.slipPerAccel * std::max(0.0, aH - T.slipFreeAccel));
        wheelV += rollV * (1 + T.scaleV) * (1 - slipV) + T.wheelNoise * std::sqrt(std::fabs(rollV)) * N01(rng);
        wheelH -= rollHLeft * (1 + T.scaleH) * (1 - slipH) + T.wheelNoise * std::sqrt(std::fabs(rollHLeft)) * N01(rng);
        imuDeg += -radToDeg(dth) * (1 + T.imuScale) + 0.0005 * N01(rng);
        hist.push_back({wheelV, wheelH, imuDeg, x, y, th});

        for (int i = 0; i < nS; i++) {
            double finish = phase[i] + nextSampleIdx[i] * T.sensorPeriodMs;
            if (ms < finish + T.sensorProcMs) continue;
            nextSampleIdx[i]++;
            int at = std::clamp((int)std::lround(finish - T.sensorWindowMs / 2), 0, (int)hist.size() - 1);
            const Hist& h = hist[at];
            RayHit hit = raycast(h.x, h.y, h.th, trueMounts[i], trueCfg.fieldHalf);
            double d = hit.distance;
            double cone = degToRad(T.coneHalfDeg);
            d *= std::cos(hit.incidence) / std::cos(std::max(0.0, hit.incidence - cone));
            d += std::max(T.sensorNoiseMin, T.sensorNoiseFrac * d) * N01(rng);
            if (U01(rng) < T.blockedProb) d *= 0.3 + 0.6 * U01(rng);
            lastReportedMm[i] = d > 78.74 ? kDistanceNothing : std::max(1, (int)std::lround(d * 25.4));
        }

        if (ms % filterCfg.loopMs == 0 && ms > 0) {
            RawInputs in;
            in.timeMs = ms;
            /* Gives back what the wheels and IMU read "delay" ms ago, rounded to the 5 ms steps they update in. */
            auto heldAt = [&](double delay) {
                int t = (int)(std::floor((ms - delay) / 5.0) * 5);
                return hist[std::clamp(t, 0, (int)hist.size() - 1)];
            };
            in.verticalInches = heldAt(T.wheelDelayMs).wheelV;
            in.horizontalInches = heldAt(T.wheelDelayMs).wheelH;
            in.imuRotationDeg = heldAt(T.imuDelayMs).imu;
            for (int i = 0; i < nS; i++) in.distanceMm[i] = lastReportedMm[i], in.confidence[i] = 63;
            L.step(in);
            const StepReport& r = L.report();
            for (int i = 0; i < nS; i++) {
                if (r.status[i] == SensorStatus::Used) res.used++, res.nisUsed.push_back(r.nis[i]);
                if (r.status[i] == SensorStatus::Gated) res.gated++;
            }
            if (r.recovered) res.recoveries++;
            res.posErr.push_back(std::hypot(L.x() - x, L.y() - y));
            res.headErr.push_back(std::fabs(std::remainder(L.headingDeg() - thetaToHeading(th), 360.0)));
            if (logOut) {
                writeLogLine(logOut, in, L, pendingMark.c_str());
                pendingMark.clear();
            }
        }
        if (done || ms > 120000) break;
    }
    res.scaleV = L.filter().scaleVertical();
    res.scaleH = L.filter().scaleHorizontal();
    return res;
}

/* The "sim" command. Sets up the pretend robot's flaws from the options, then runs the pretend
   route many times with three sets of settings: the old ones, the new ones, and the new ones plus
   learning the wheel accuracy. Prints a table comparing how far off each one was (on average, 95% of
   the time, and at worst), how far off at each stop, heading error, how honest the tracker was about
   how unsure it was, and how many readings were used or ignored. */
static int cmdSim(const Args& a) {
    Truth T;
    T.wheelDelayMs = 2 + std::max(0.0, a.num("true-imu-lead", 4));
    T.imuDelayMs = 2 + std::max(0.0, -a.num("true-imu-lead", 4));
    double trueLatency = a.num("true-latency", 26);
    T.sensorProcMs = std::max(0.0, trueLatency - T.sensorWindowMs / 2);
    T.scaleV = a.num("true-scale", 0.01);
    T.scaleH = -0.8 * T.scaleV;
    T.slipPerAccel = a.num("slip", 4e-4);
    T.imuScale = a.num("imu-scale", T.imuScale);
    T.fieldHalfErr = a.num("field-err", T.fieldHalfErr);
    T.blockedProb = a.num("blocked", T.blockedProb);
    T.coneHalfDeg = a.num("cone", T.coneHalfDeg);
    T.amax = a.num("amax", T.amax);
    int runs = (int)a.num("runs", 20);
    unsigned seed = (unsigned)a.num("seed", 1);
    double speed = a.num("speed", 1.0);
    std::string route = a.str("route", "auto");

    RobotConfig cfg = simRobot();
    if (a.has("latency")) cfg.sensorLatencyMs = a.num("latency", 25);
    if (a.has("imu-lead")) cfg.imuLeadMs = a.num("imu-lead", 0);

    Tuning oldT = oldTuning(), newT;
    if (!applySets(newT, a)) return 1;
    Tuning withScale = newT;
    withScale.estimateWheelScale = true;

    std::printf("sim: route %s, %d runs, speed %.2f | truth: latency %.0f ms, IMU leads %.0f ms, wheel scale %+.3f/%+.3f, "
                "slip %.1e/(in/s^2), field +%.2f in, cone %.0f deg, %.0f%% blocked\n",
                route.c_str(), runs, speed, trueLatency, T.wheelDelayMs - T.imuDelayMs, T.scaleV, T.scaleH,
                T.slipPerAccel, T.fieldHalfErr, T.coneHalfDeg, 100 * T.blockedProb);
    std::printf("filter assumes latency %.0f ms, IMU lead %.0f ms\n\n", cfg.sensorLatencyMs, cfg.imuLeadMs);

    struct Case { const char* name; Tuning t; };
    std::vector<Case> cases = {{"OLD (walls only when stopped)", oldT}, {"NEW", newT}, {"NEW + wheel scale states", withScale}};
    std::printf("%-31s %8s %8s %8s | %9s %9s | %6s %6s %5s %5s | %s\n", "", "mean err", "p95", "max", "arrive", "arrive p95",
                "hdg", "NIS", "used", "gated", "scale v/h (true)");
    for (size_t k = 0; k < cases.size(); k++) {
        std::vector<double> pe, he, ae, nis;
        double sv = 0, sh = 0;
        int used = 0, gated = 0;
        for (int r = 0; r < runs; r++) {
            FILE* logOut = nullptr;
            if (r == 0 && k == 1 && a.has("log")) logOut = std::fopen(a.str("log", "").c_str(), "w");
            SimResult res = simulate(cfg, cases[k].t, T, seed + r, speed, route, logOut);
            if (logOut) std::fclose(logOut);
            pe.insert(pe.end(), res.posErr.begin(), res.posErr.end());
            he.insert(he.end(), res.headErr.begin(), res.headErr.end());
            ae.insert(ae.end(), res.arriveErr.begin(), res.arriveErr.end());
            nis.insert(nis.end(), res.nisUsed.begin(), res.nisUsed.end());
            used += res.used, gated += res.gated;
            sv += res.scaleV / runs, sh += res.scaleH / runs;
        }
        double mean = 0, hmean = 0, nmean = 0;
        for (double e : pe) mean += e / pe.size();
        for (double e : he) hmean += e / he.size();
        for (double e : nis) nmean += e / std::max<size_t>(1, nis.size());
        double amean = 0;
        for (double e : ae) amean += e / std::max<size_t>(1, ae.size());
        std::printf("%-31s %8.2f %8.2f %8.2f | %9.2f %9.2f | %6.2f %6.2f %5d %5d | %+.3f/%+.3f (%+.3f/%+.3f)\n",
                    cases[k].name, mean, percentile(pe, 0.95), percentile(pe, 1.0), amean, percentile(ae, 0.95), hmean,
                    nmean, used / runs, gated / runs, sv, sh, T.scaleV, T.scaleH);
    }
    std::printf("\nerr = position error over the whole run (in). arrive = error at the moment each move stops, i.e.\n"
                "where the robot is when it grabs/scores. hdg = mean heading error (deg). NIS = mean (innovation/sigma)^2\n"
                "of used readings: ~1 means the filter's uncertainty is honest, >>1 overconfident.\n");
    if (a.has("log")) std::printf("wrote the first NEW run to %s\n", a.str("log", "").c_str());
    return 0;
}

/* ---------------------------------------------------------------- replay */

/* What replaying a recording measured: for each distance reading, the difference between what the
   sensor saw and what the tracker expected (split into moving and parked), how many readings each
   sensor offered, had used, and had ignored, and more. */
struct ReplayStats {
    std::vector<double> innovMoving, innovParked, nisMoving, nisParked;
    std::vector<double> stopCorrection; /* how far the position still moved in the 250 ms after each stop */
    int used[kMaxSensors] = {}, gated[kMaxSensors] = {}, offered[kMaxSensors] = {};
    int recoveries = 0;
    double maxDiffFromLog = 0;
    double scaleV = 0, scaleH = 0;
};

/* Plays a recording back through the position tracker, line by line, starting where the robot
   started. Whenever the robot reset its position (a route set it, a distance reset, or it was
   paused), it resets here too. Keeps track of how each distance reading went, how much the position
   kept changing right after each stop, and the biggest gap from what the robot itself recorded.
   If csv is given, saves the replayed position at every step. */
static ReplayStats replay(const Log& log, const Tuning& tuning, const RobotConfig& cfg, FILE* csv) {
    ReplayStats st;
    Localizer L(cfg, tuning);
    const LogRow& first = log.rows.front();
    L.reset(first.x, first.y, first.heading, 3.0, 0.5);
    bool wasParked = true;
    double stopX = 0, stopY = 0;
    std::uint32_t stopMs = 0;
    bool watchingStop = false;
    if (csv) std::fprintf(csv, "t_ms,x,y,heading,logged_x,logged_y,logged_heading,var_x,scale_v,scale_h,speed,used\n");
    for (const LogRow& r : log.rows) {
        L.step(r.in);
        if (r.event.find("external setPose") != std::string::npos || r.event.find("paused") != std::string::npos)
            L.reset(r.x, r.y, r.heading, 3.0, 0.5);
        const StepReport& rep = L.report();
        bool moving = rep.speedInPerS > 10;
        for (int i = 0; i < L.sensorCount(); i++) {
            if (rep.status[i] == SensorStatus::Used || rep.status[i] == SensorStatus::Gated) {
                st.offered[i]++;
                double innov = rep.reading[i] - rep.predicted[i];
                (moving ? st.innovMoving : st.innovParked).push_back(innov);
                (moving ? st.nisMoving : st.nisParked).push_back(rep.nis[i]);
            }
            if (rep.status[i] == SensorStatus::Used) st.used[i]++;
            if (rep.status[i] == SensorStatus::Gated) st.gated[i]++;
        }
        if (rep.recovered) st.recoveries++;
        bool parked = rep.speedInPerS < 1 && rep.turnRateDegPerS < 5;
        if (parked && !wasParked) {
            stopX = L.x(), stopY = L.y(), stopMs = r.in.timeMs;
            watchingStop = true;
        }
        if (watchingStop && (!parked || r.in.timeMs - stopMs >= 250)) {
            if (r.in.timeMs - stopMs >= 250) st.stopCorrection.push_back(std::hypot(L.x() - stopX, L.y() - stopY));
            watchingStop = false;
        }
        wasParked = parked;
        st.maxDiffFromLog = std::max(st.maxDiffFromLog, std::hypot(L.x() - r.x, L.y() - r.y));
        if (csv)
            std::fprintf(csv, "%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5g,%.5f,%.5f,%.1f,%d\n", (unsigned)r.in.timeMs, L.x(), L.y(),
                         L.headingDeg(), r.x, r.y, r.heading, L.filter().covariance()[0][0], L.filter().scaleVertical(),
                         L.filter().scaleHorizontal(), rep.speedInPerS, rep.used);
    }
    st.scaleV = L.filter().scaleVertical();
    st.scaleH = L.filter().scaleHorizontal();
    return st;
}

/* Gives back the average of a list (or "not a number" if it's empty). */
static double meanOf(const std::vector<double>& v) {
    double s = 0;
    for (double e : v) s += e;
    return v.empty() ? NAN : s / v.size();
}

/* The "replay" command. Reads the recording, applies any setting changes, replays it, and prints
   a report: how many readings each sensor offered / had used / had ignored, how far off readings
   typically were while moving and while parked, how much the position still moved after stops
   (smaller means it fixed errors while driving), and the wheel accuracy guess. */
static int cmdReplay(const Args& a) {
    if (a.pos.empty()) {
        std::fprintf(stderr, "usage: ukf_tool replay ukf_log.csv [--set k=v] [--csv out.csv]\n");
        return 1;
    }
    Log log;
    if (!readLog(a.pos[0], (int)a.num("run", -1), log)) return 1;
    RobotConfig cfg = log.cfg;
    if (a.has("latency")) cfg.sensorLatencyMs = a.num("latency", 25);
    if (a.has("imu-lead")) cfg.imuLeadMs = a.num("imu-lead", 0);
    Tuning t;
    if (!applySets(t, a)) return 1;
    FILE* csv = a.has("csv") ? std::fopen(a.str("csv", "").c_str(), "w") : nullptr;
    ReplayStats s = replay(log, t, cfg, csv);
    if (csv) std::fclose(csv);

    std::printf("latency %.0f ms, IMU lead %.0f ms, %s\n\n", cfg.sensorLatencyMs, cfg.imuLeadMs,
                t.useWhileMoving ? "walls used while moving" : "old speed gate");
    std::printf("%-8s %8s %8s %8s\n", "sensor", "offered", "used", "gated");
    for (int i = 0; i < (int)cfg.sensors.size(); i++)
        std::printf("%-8s %8d %8d %8d\n", cfg.sensors[i].name, s.offered[i], s.used[i], s.gated[i]);
    /* Gives back the typical size of the values in a list. Values 6 inches or more are left out,
       since those are almost always beams blocked by something. */
    auto rms = [](const std::vector<double>& v) {
        double s2 = 0;
        int n = 0;
        for (double e : v)
            if (std::fabs(e) < 6) s2 += e * e, n++;
        return n ? std::sqrt(s2 / n) : NAN;
    };
    std::printf("\nreadings while moving: %zu, innovation rms %.2f in, median NIS %.2f\n", s.innovMoving.size(),
                rms(s.innovMoving), median(s.nisMoving));
    std::printf("readings while parked: %zu, innovation rms %.2f in, median NIS %.2f\n", s.innovParked.size(),
                rms(s.innovParked), median(s.nisParked));
    std::printf("  (median NIS should be ~0.45 if the uncertainty is honest; much bigger = overconfident)\n");
    std::printf("in the 250 ms after each stop the pose still moved: mean %.2f in, p95 %.2f in over %zu stops\n",
                meanOf(s.stopCorrection), percentile(s.stopCorrection, 0.95), s.stopCorrection.size());
    std::printf("  (that's error the robot carried INTO the stop; smaller = corrected while driving)\n");
    std::printf("lost recoveries: %d   wheel scale estimate: vertical %+.4f, horizontal %+.4f\n", s.recoveries,
                s.scaleV, s.scaleH);
    std::printf("biggest difference from the pose the robot logged: %.2f in\n", s.maxDiffFromLog);
    return 0;
}

/* ---------------------------------------------------------------- fit */

/* The "fit" command. Measures three things from a recording (best from ukfCalibration()):
   1) imuLeadMs: how far ahead the IMU is compared to the tracking wheels. When spinning in place,
      the sideways tracking wheel should roll an exact amount per degree turned. It tries IMU time
      shifts from -20 to +20 ms and picks the one where the wheel and the IMU agree best. Only uses
      fast spins in place.
   2) sensorLatencyMs: how late the distance readings arrive. While driving straight at the wall,
      the front reading plus how far the wheel has rolled should stay the same, but only if both are
      from the same moment. It tries delays from 0 to 120 ms and picks the one that keeps it most
      steady. This doesn't use the tracker at all, so the tracker can't hide the timing error.
      The tracker already adds half a loop on its own, so that is taken off the answer.
   3) Tracking wheel accuracy at each speed: compares how far the wall moved (parked readings before
      and after each drive) to how far the wheel says it rolled. For spins, shows how much the robot
      shifted.
   At the end it says where to put the numbers. */
static int cmdFit(const Args& a) {
    if (a.pos.empty()) {
        std::fprintf(stderr, "usage: ukf_tool fit ukf_log.csv\n");
        return 1;
    }
    Log log;
    if (!readLog(a.pos[0], (int)a.num("run", -1), log)) return 1;
    const RobotConfig& cfg0 = log.cfg;
    const auto& rows = log.rows;

    double hF = cfg0.odom.horizontalWheelForward, vR = cfg0.odom.verticalWheelRight;
    /* Gives back the IMU reading at time t (ms), estimated between the two nearest lines. */
    auto imuAt = [&](double t) {
        auto it = std::lower_bound(rows.begin(), rows.end(), t,
                                   [](const LogRow& r, double tt) { return r.in.timeMs < tt; });
        if (it == rows.begin()) return it->in.imuRotationDeg;
        if (it == rows.end()) return rows.back().in.imuRotationDeg;
        const LogRow& b = *it;
        const LogRow& p = *(it - 1);
        double f = (t - p.in.timeMs) / std::max(1.0, (double)b.in.timeMs - p.in.timeMs);
        return p.in.imuRotationDeg + f * (b.in.imuRotationDeg - p.in.imuRotationDeg);
    };
    double bestLead = 0, bestCost = INFINITY;
    int turningSteps = 0;
    std::printf("\n1) IMU lead (from turns: horizontal wheel minus offset * turn)\n");
    for (double lead = -20; lead <= 20.01; lead += 1) {
        double cost = 0;
        int n = 0;
        for (size_t k = 1; k < rows.size(); k++) {
            double dt = rows[k].in.timeMs - rows[k - 1].in.timeMs;
            double dImu = imuAt(rows[k].in.timeMs - lead) - imuAt(rows[k - 1].in.timeMs - lead);
            if (dt <= 0 || std::fabs(dImu) / dt * 1000 < 150) continue;
            double dV = rows[k].in.verticalInches - rows[k - 1].in.verticalInches;
            double dTheta = -degToRad(dImu);
            if (std::fabs(dV - vR * dTheta) > 0.3) continue;
            double hLeft = -(rows[k].in.horizontalInches - rows[k - 1].in.horizontalInches);
            double resid = hLeft - hF * dTheta;
            cost += resid * resid;
            n++;
        }
        if (lead == 0) turningSteps = n;
        if (n > 50 && cost / n < bestCost) bestCost = cost / n, bestLead = lead;
    }
    if (turningSteps < 50) std::printf("   not enough fast spins in place in this log (run ukfCalibration())\n");
    else std::printf("   best imuLeadMs = %.0f  (residual %.4f in/step rms over %d spinning steps)\n", bestLead,
                     std::sqrt(bestCost), turningSteps);

    std::printf("\n2) sensorLatencyMs (ukfCalibration drives: front reading + wheel distance should stay flat)\n");
    int front = -1;
    for (size_t i = 0; i < cfg0.sensors.size(); i++)
        if (std::string(cfg0.sensors[i].name) == "front") front = (int)i;
    std::vector<size_t> marks;
    for (size_t k = 0; k < rows.size(); k++)
        if (!rows[k].event.empty() && rows[k].event.rfind("cal_", 0) == 0) marks.push_back(k);
    /* Gives back the vertical tracking wheel reading at time t (ms), estimated between the two nearest lines. */
    auto verticalAt = [&](double t) {
        auto it = std::lower_bound(rows.begin(), rows.end(), t,
                                   [](const LogRow& r, double tt) { return r.in.timeMs < tt; });
        if (it == rows.begin()) return it->in.verticalInches;
        if (it == rows.end()) return rows.back().in.verticalInches;
        const LogRow& b = *it;
        const LogRow& p = *(it - 1);
        double f = (t - p.in.timeMs) / std::max(1.0, (double)b.in.timeMs - p.in.timeMs);
        return p.in.verticalInches + f * (b.in.verticalInches - p.in.verticalInches);
    };
    std::vector<std::vector<std::pair<double, double>>> drives;
    for (size_t m = 0; m + 1 < marks.size() && front >= 0; m++) {
        const std::string& ev = rows[marks[m]].event;
        if (ev.rfind("cal_back_", 0) != 0 && ev.rfind("cal_fwd_", 0) != 0) continue;
        size_t from = marks[m] >= 30 ? marks[m] - 30 : 0, to = std::min(rows.size(), marks[m + 1] + 50);
        std::vector<std::pair<double, double>> d;
        int prevMm = -1;
        for (size_t k = from; k < to; k++) {
            int mm = rows[k].in.distanceMm[front];
            if (mm != prevMm && mm > 0 && mm < 9999) d.push_back({(double)rows[k].in.timeMs, mm / 25.4});
            prevMm = mm;
        }
        if (d.size() > 10) drives.push_back(d);
    }
    if (drives.empty()) {
        std::printf("   no ukfCalibration() drives in this log\n");
    } else {
        double bestDelay = 0, bestCostL = INFINITY;
        for (double delay = 0; delay <= 120.01; delay += 2) {
            double cost = 0;
            int n = 0;
            for (const auto& d : drives) {
                std::vector<double> e;
                for (const auto& [t0, r] : d) e.push_back(r + verticalAt(t0 - delay));
                double med = median(e);
                for (double v : e)
                    if (std::fabs(v - med) < 4) cost += (v - med) * (v - med), n++;
            }
            if (n && cost / n < bestCostL) bestCostL = cost / n, bestDelay = delay;
        }
        double latency = std::max(0.0, bestDelay - 0.5 * cfg0.loopMs);
        std::printf("   best delay %.0f ms (rms %.2f in over %zu drives) -> sensorLatencyMs = %.0f\n", bestDelay,
                    std::sqrt(bestCostL), drives.size(), latency);
    }

    std::printf("\n3) vertical wheel scale vs speed (ukfCalibration drives)\n");
    /* Gives back the middle front sensor reading from the last second of a rest between lines from and to. */
    auto parkedFront = [&](size_t from, size_t to) {
        std::vector<double> v;
        for (size_t k = from; k < to; k++) {
            if (rows[to - 1].in.timeMs - rows[k].in.timeMs > 1000) continue;
            int mm = rows[k].in.distanceMm[front];
            if (mm > 0 && mm < 9999) v.push_back(mm / 25.4);
        }
        return median(v);
    };
    bool anyCal = false;
    for (size_t m = 0; m + 2 < marks.size() && front >= 0; m++) {
        const std::string& ev = rows[marks[m]].event;
        bool drive = ev.rfind("cal_back_", 0) == 0 || ev.rfind("cal_fwd_", 0) == 0;
        bool spin = ev.rfind("cal_spin_", 0) == 0;
        if (!drive && !spin) continue;
        if (m == 0) continue;
        size_t prevStart = marks[m - 1], segStart = marks[m];
        size_t afterStart = marks[m + 1], afterEnd = m + 2 < marks.size() ? marks[m + 2] : rows.size();
        if (spin && m + 4 < marks.size()) afterStart = marks[m + 3], afterEnd = marks[m + 4];
        double before = parkedFront(prevStart, segStart), after = parkedFront(afterStart, afterEnd);
        if (!std::isfinite(before) || !std::isfinite(after)) continue;
        anyCal = true;
        if (drive) {
            double wall = before - after;
            double odomD = rows[afterEnd - 1].in.verticalInches - rows[segStart].in.verticalInches;
            double maxSpeed = 0;
            for (size_t k = segStart; k < afterStart; k++) maxSpeed = std::max(maxSpeed, rows[k].speed);
            std::printf("   %-14s wall says %+7.2f in, wheel says %+7.2f in -> wheel reads %+5.1f%%%s\n", ev.c_str(), wall,
                        odomD, 100 * (odomD / wall - 1), maxSpeed > 0 ? "" : "");
        } else {
            std::printf("   %-16s front reading moved %+.2f in across the spin (squared back up)\n", ev.c_str(),
                        after - before);
        }
    }
    if (!anyCal) std::printf("   no ukfCalibration() markers in this log\n");
    std::printf("\nPut the numbers in robotConfig() in main.cpp (sensorLatencyMs, imuLeadMs). A wheel that reads\n"
                "long at every speed: fix TRACKING_WHEEL_DIAMETER. Only at high speed: that's slip, the filter's\n"
                "wheelVarPerInchPerAccel and scale states cover it.\n");
    return 0;
}

/* Starts the tool: picks sim, replay, or fit based on the first word typed. */
int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: ukf_tool sim|replay|fit ... (see the top of tools/ukf_tool.cpp)\n");
        return 1;
    }
    Args a = parseArgs(argc, argv);
    std::string cmd = argv[1];
    if (cmd == "sim") return cmdSim(a);
    if (cmd == "replay") return cmdReplay(a);
    if (cmd == "fit") return cmdFit(a);
    std::fprintf(stderr, "unknown command %s\n", cmd.c_str());
    return 1;
}
