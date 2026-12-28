#include "localization/localizer.hpp"

#include <algorithm>
#include <cmath>

namespace loc {

/* Gives back a short word for what happened to a sensor reading, for logs and the screen. */
const char* statusName(SensorStatus s) {
    switch (s) {
        case SensorStatus::Used: return "used";
        case SensorStatus::NoReading: return "no reading";
        case SensorStatus::LowConfidence: return "low confidence";
        case SensorStatus::OutOfRange: return "out of range";
        case SensorStatus::Waiting: return "waiting";
        case SensorStatus::Turning: return "turning";
        case SensorStatus::Moving: return "moving";
        case SensorStatus::Steep: return "steep";
        case SensorStatus::Gated: return "gated";
    }
    return "?";
}

/* Copies the tuning knobs and robot measurements into the settings the filter uses, changing
   degrees to radians where needed. The robot's center can't get closer to a wall than half of the
   robot's narrower side, so that sets how far x and y are allowed to go. */
Ukf::Params Localizer::filterParams(const RobotConfig& robot, const Tuning& tuning) {
    Ukf::Params p;
    p.alpha = tuning.alpha;
    p.beta = tuning.beta;
    p.kappa = tuning.kappa;
    p.fieldHalf = robot.fieldHalf;
    p.positionBound = robot.fieldHalf - 0.5 * std::min(robot.robotWidth, robot.robotLength);
    p.gateSigmas = tuning.gateSigmas;
    p.gateLongSigmas = tuning.gateLongSigmas;
    p.maxIncidenceRad = degToRad(tuning.maxIncidenceDeg);
    p.beamHalfAngleRad = degToRad(tuning.beamHalfAngleDeg);
    p.angleSigmaGain = tuning.angleSigmaGain;
    p.estimateScale = tuning.estimateWheelScale;
    p.scaleSigma = tuning.wheelScaleSigma;
    p.scaleBound = tuning.wheelScaleBound;
    return p;
}

/* Sets up the tracker: saves the settings, tells the filter where each distance sensor is on the
   robot, and starts the robot at (0, 0) facing forward. */
Localizer::Localizer(const RobotConfig& robot, const Tuning& tuning)
    : robot_(robot), tuning_(tuning), ukf_(filterParams(robot, tuning)) {
    sensorCount_ = std::min<int>(robot_.sensors.size(), kMaxSensors);
    for (int i = 0; i < sensorCount_; i++) {
        const DistanceSensorConfig& s = robot_.sensors[i];
        mounts_[i] = mountFromRobotFrame(s.right, s.forward, s.angleDeg);
    }
    ukf_.setMounts(mounts_, sensorCount_);
    reset(0, 0, 0);
}

/* Puts the robot at a new spot (LemLib style: inches, heading in degrees clockwise from +Y).
   positionSigma and headingSigmaDeg say how unsure we are about that spot. Also clears the
   "getting un-lost" scores so old disagreements don't carry over. */
void Localizer::reset(double x, double y, double headingDeg, double positionSigma, double headingSigmaDeg) {
    double ps = positionSigma * positionSigma;
    double hs = degToRad(headingSigmaDeg) * degToRad(headingSigmaDeg);
    double P[3][3] = {{ps, 0, 0}, {0, ps, 0}, {0, 0, hs}};
    ukf_.reset(x, y, headingToTheta(headingDeg), P);
    for (int k = 0; k < 3; k++) predicted_[k] = ukf_.state()[k];
    for (int i = 0; i < kMaxSensors; i++) nisEma_[i] = signEma_[i] = 0;
    lostActive_ = false;
}

/* ---- Short history of past readings ---- */

/* Saves this loop's raw wheel and IMU numbers into a short rolling history (the oldest one gets
   written over once it's full). */
void Localizer::pushRaw(const RawInputs& in) {
    raw_[rawNext_] = {in.timeMs, in.verticalInches, in.horizontalInches, in.imuRotationDeg};
    rawNext_ = (rawNext_ + 1) % kRawHist;
    rawCount_ = std::min(rawCount_ + 1, kRawHist);
}

/* Looks up what the wheels and IMU read at time t. Searches from newest to oldest; if t falls
   between two saved readings, it blends them. If t is newer than everything, gives the newest;
   if older than everything, gives the oldest. */
Localizer::RawSample Localizer::rawAt(double t) const {
    int newest = (rawNext_ - 1 + kRawHist) % kRawHist;
    RawSample after = raw_[newest];
    if (t >= after.t) return after;
    for (int k = 1; k < rawCount_; k++) {
        RawSample before = raw_[(newest - k + kRawHist) % kRawHist];
        if (t >= before.t) {
            double span = (double)after.t - before.t;
            double f = span > 0 ? (t - before.t) / span : 1;
            return {(std::uint32_t)std::max(0.0, t), before.v + f * (after.v - before.v), before.h + f * (after.h - before.h),
                    before.imu + f * (after.imu - before.imu)};
        }
        after = before;
    }
    return after;
}

/* Same idea as rawAt(), but looks up the wheel-only position (x, y, angle) at time t. */
Localizer::OdomSample Localizer::odomAt(double t) const {
    int newest = (odomNext_ - 1 + kOdomHist) % kOdomHist;
    OdomSample after = odom_[newest];
    if (t >= after.t) return after;
    for (int k = 1; k < odomCount_; k++) {
        OdomSample before = odom_[(newest - k + kOdomHist) % kOdomHist];
        if (t >= before.t) {
            double span = (double)after.t - before.t;
            double f = span > 0 ? (t - before.t) / span : 1;
            return {(std::uint32_t)std::max(0.0, t), before.x + f * (after.x - before.x), before.y + f * (after.y - before.y),
                    before.th + f * (after.th - before.th)};
        }
        after = before;
    }
    return after;
}

/* Works out where the robot was at time t compared to where it is now, from the robot's point of
   view: how many inches forward, how many inches left, and how much it has turned since.
   The filter uses this to check a late-arriving distance reading against the right spot. */
void Localizer::backAt(double t, double back[3]) const {
    back[0] = back[1] = back[2] = 0;
    if (odomCount_ == 0) return;
    OdomSample now = odom_[(odomNext_ - 1 + kOdomHist) % kOdomHist];
    OdomSample then = odomAt(t);
    double dx = then.x - now.x, dy = then.y - now.y;
    double c = std::cos(now.th), s = std::sin(now.th);
    back[0] = c * dx + s * dy;
    back[1] = -s * dx + c * dy;
    back[2] = then.th - now.th;
}

/* ---- One loop of the tracker ---- */

/* Runs one loop of the position tracker with this loop's raw sensor numbers.
   1. Line up the IMU and wheels in time: whichever one runs ahead is read from slightly in the past.
      The very first loop just saves the numbers, since there's nothing to compare to yet.
   2. Work out how much each wheel rolled and the IMU turned since last loop. A jump bigger than
      any robot could make in one loop means something reset the sensors (chassis.calibrate(),
      imu.reset()), so that loop counts as "didn't move" and it carries on from the new zero.
   3. Take out the part of each wheel's reading that comes from the robot turning (a wheel away
      from the center gets dragged along in a turn) to get how the robot itself moved.
   4. Keep a wheel-only position history, used to find speed, how fast speed is changing, and
      where the robot was when a late distance reading was taken.
   5. Move the filter's guess. How much doubt this adds grows with distance moved, not time
      (a wheel that isn't turning makes no error), so it doesn't matter how often this runs.
      Hard speeding up and braking add more (wheels bounce and skid), and turning adds some too,
      because the wheel turn-correction in step 3 depends on the IMU.
   6. Check if the robot is spinning too fast to use distance readings (or, the old way, if it
      hasn't stopped yet).
   7. Check each distance reading: skip it if there's no reading, the sensor isn't sure, it's too
      close or far, it's the same number as before (not fresh), or the robot is moving wrong.
      Each fresh reading is used once; a parked robot's reading may never change, so it's reused
      every reuseMs. A reading shows where the robot was when it was measured, not where it is
      now, so it's matched up with that earlier spot. It's trusted less the faster its distance
      is changing, since a small timing mistake then means a bigger distance mistake.
   8. Nudge the guess with the readings, and record what happened to each one, plus how much the
      distance sensors moved the position this loop.
   9. Getting un-lost: each sensor keeps a running score of how surprising its readings are, and
      whether they tend to read long or short. One sensor reading short usually just means
      something is in the way. But if several disagree at once, or one keeps reading LONG (nothing
      in the way can do that), for lostMs, the tracker itself is wrong and would keep throwing out
      the truth forever. So it makes itself less sure, letting the walls pull it back. */
void Localizer::step(const RawInputs& in) {
    report_ = StepReport();
    pushRaw(in);

    double imuDelay = std::max(0.0, robot_.imuLeadMs), wheelDelay = std::max(0.0, -robot_.imuLeadMs);
    RawSample wheels = rawAt((double)in.timeMs - wheelDelay);
    RawSample imu = rawAt((double)in.timeMs - imuDelay);
    RawSample aligned = {in.timeMs, wheels.v, wheels.h, imu.imu};

    if (!havePrev_) {
        prevAligned_ = aligned;
        prevMs_ = in.timeMs;
        havePrev_ = true;
        odom_[0] = {in.timeMs, 0, 0, 0};
        odomCount_ = 1;
        odomNext_ = 1;
        for (int i = 0; i < sensorCount_; i++) report_.status[i] = SensorStatus::Waiting;
        return;
    }

    double dt = (in.timeMs - prevMs_) / 1000.0;
    if (!(dt > 0)) dt = robot_.loopMs / 1000.0;
    prevMs_ = in.timeMs;

    double dV = aligned.v - prevAligned_.v;
    double dH = aligned.h - prevAligned_.h;
    double dRot = aligned.imu - prevAligned_.imu;
    prevAligned_ = aligned;
    if (!std::isfinite(dV) || std::fabs(dV) > 20) dV = 0;
    if (!std::isfinite(dH) || std::fabs(dH) > 20) dH = 0;
    if (!std::isfinite(dRot) || std::fabs(dRot) > 90) dRot = 0;

    double dTheta = -degToRad(dRot); /* IMU counts clockwise in degrees, the filter counts counterclockwise in radians */
    double vRight = robot_.odom.verticalWheelRight;
    double hForward = robot_.odom.horizontalWheelForward;
    double hLeft = -dH; /* the sideways wheel counts up when moving right */

    double forward = dV - vRight * dTheta;
    double lateral = hLeft - hForward * dTheta;

    {
        double a, b;
        if (std::fabs(dTheta) < 1e-4) a = 1 - dTheta * dTheta / 6, b = dTheta / 2;
        else a = std::sin(dTheta) / dTheta, b = (1 - std::cos(dTheta)) / dTheta;
        double lx = a * forward - b * lateral, ly = b * forward + a * lateral;
        double c = std::cos(odomPose_[2]), s = std::sin(odomPose_[2]);
        odomPose_[0] += c * lx - s * ly;
        odomPose_[1] += s * lx + c * ly;
        odomPose_[2] += dTheta;
        odom_[odomNext_] = {in.timeMs, odomPose_[0], odomPose_[1], odomPose_[2]};
        odomNext_ = (odomNext_ + 1) % kOdomHist;
        odomCount_ = std::min(odomCount_ + 1, kOdomHist);
    }
    double t = in.timeMs;
    OdomSample p0 = odomAt(t), p1 = odomAt(t - 50), p2 = odomAt(t - 100);
    double v1x = (p0.x - p1.x) / 0.05, v1y = (p0.y - p1.y) / 0.05;
    double v0x = (p1.x - p2.x) / 0.05, v0y = (p1.y - p2.y) / 0.05;
    double speed = std::hypot(v1x, v1y);
    double accel = std::hypot(v1x - v0x, v1y - v0y) / 0.05;

    double drift = degToRad(tuning_.imuDriftDegPerSqrtS);
    double varTurn = tuning_.imuVarPerRad * std::fabs(dTheta);
    double floor2 = tuning_.wheelFloorSigma * tuning_.wheelFloorSigma;
    double varSpin = tuning_.wheelVarPerRad * std::fabs(dTheta);
    double perInch = tuning_.wheelVarPerInch + tuning_.wheelVarPerInchPerAccel * accel;
    OdomStep stepIn;
    stepIn.vertical = dV;
    stepIn.horizontal = hLeft;
    stepIn.dTheta = dTheta;
    stepIn.verticalRight = vRight;
    stepIn.horizontalForward = hForward;
    stepIn.sigmaForward = std::sqrt(perInch * std::fabs(dV) + floor2 + vRight * vRight * varTurn + varSpin);
    stepIn.sigmaLateral = std::sqrt(perInch * std::fabs(dH) + floor2 + hForward * hForward * varTurn + varSpin);
    stepIn.sigmaTheta = std::sqrt(varTurn + drift * drift * dt);
    stepIn.scaleVar = tuning_.wheelScaleVarPerInch * (std::fabs(dV) + std::fabs(dH));
    ukf_.predict(stepIn);
    for (int k = 0; k < 3; k++) predicted_[k] = ukf_.state()[k];

    constexpr double kSmooth = 0.2; /* how quickly the turn speed reading follows changes (0-1, bigger = faster, jumpier) */
    turnEma_ += kSmooth * (std::fabs(dRot) / dt - turnEma_);
    bool turning = turnEma_ > tuning_.maxTurnRateDegPerS;
    bool slowNow = speed <= tuning_.maxSpeedInPerS && !turning;
    if (slowNow && !slow_) slowSinceMs_ = in.timeMs;
    slow_ = slowNow;
    bool settled = tuning_.useWhileMoving ? !turning
                                          : slow_ && in.timeMs - slowSinceMs_ >= (std::uint32_t)tuning_.settleMs;
    report_.turnRateDegPerS = turnEma_;
    report_.speedInPerS = speed;
    report_.accelInPerS2 = accel;
    report_.settled = settled;

    Measurement z[kMaxSensors];
    int sensorOf[kMaxSensors];
    int count = 0;
    for (int i = 0; i < sensorCount_; i++) {
        report_.reading[i] = -1;
        int mm = in.distanceMm[i];
        if (mm == kDistanceError || mm <= 0 || mm >= kDistanceNothing) {
            report_.status[i] = SensorStatus::NoReading;
            continue;
        }
        if (mm > 200 && in.confidence[i] < tuning_.minConfidence) {
            report_.status[i] = SensorStatus::LowConfidence;
            continue;
        }
        double inches = mm / 25.4;
        report_.reading[i] = inches;
        if (inches < tuning_.minRange || inches > robot_.sensors[i].maxRange) {
            report_.status[i] = SensorStatus::OutOfRange;
            continue;
        }
        bool changed = mm != lastRawMm_[i];
        lastRawMm_[i] = mm;
        bool reuse = !everUsed_[i] || in.timeMs - lastUsedMs_[i] >= (std::uint32_t)tuning_.reuseMs;
        if (!changed && !reuse) {
            report_.status[i] = SensorStatus::Waiting;
            continue;
        }
        if (!settled) {
            report_.status[i] = turning ? SensorStatus::Turning : SensorStatus::Moving;
            continue;
        }

        /* How old the reading is: the sensor's delay, plus half a loop because the new number
           showed up some time during the last loop. */
        double age = robot_.sensorLatencyMs + 0.5 * robot_.loopMs;
        Measurement& m = z[count];
        m.mount = i;
        m.range = inches;
        backAt(t - age, m.back);
        report_.ageMs[i] = age;

        /* How much to trust it adds up four things: the sensor's normal error, not knowing its
           delay exactly, not knowing when in the loop it arrived, and the wheels' error over the
           short distance it was shifted back. */
        double back2[3];
        backAt(t - age - 20, back2);
        double rangeRate = (ukf_.expectedFrom(ukf_.state(), m.back, i).distance -
                            ukf_.expectedFrom(ukf_.state(), back2, i).distance) / 0.02;
        rangeRate = std::clamp(rangeRate, -300.0, 300.0); /* a huge number here means the beam jumped to a different wall */
        double base = std::max(tuning_.distSigmaMin, tuning_.distSigmaFrac * inches);
        double latS = rangeRate * tuning_.latencySigmaMs / 1000.0;
        double loopS = rangeRate * robot_.loopMs / 1000.0;
        double shift = std::hypot(m.back[0], m.back[1]);
        m.sigma = std::sqrt(base * base + latS * latS + loopS * loopS / 12.0 + tuning_.wheelVarPerInch * shift);
        sensorOf[count] = i;
        count++;
    }

    UpdateStats stats = ukf_.update(z, count);
    ukf_.floorPosition(tuning_.minPositionSigma);
    for (int k = 0; k < count; k++) {
        int i = sensorOf[k];
        lastUsedMs_[i] = in.timeMs;
        everUsed_[i] = true;
        report_.predicted[i] = stats.predicted[k];
        report_.nis[i] = stats.nis[k];
        switch (stats.verdict[k]) {
            case Verdict::Used: report_.status[i] = SensorStatus::Used; break;
            case Verdict::Gated: report_.status[i] = SensorStatus::Gated; break;
            case Verdict::Steep: report_.status[i] = SensorStatus::Steep; break;
        }
    }
    report_.used = stats.used;
    report_.corrX = ukf_.state()[0] - predicted_[0];
    report_.corrY = ukf_.state()[1] - predicted_[1];
    report_.corrHeadingDeg = -radToDeg(normalizeAngle(ukf_.state()[2] - predicted_[2]));

    constexpr double kEma = 0.35; /* how fast the surprise score follows new readings; readings come about every 30 ms, so it remembers about 100 ms */
    for (int k = 0; k < count; k++) {
        if (stats.verdict[k] == Verdict::Steep) continue;
        int i = sensorOf[k];
        double nis = std::min(stats.nis[k], 100.0); /* capped so one wild reading can't decide it alone */
        nisEma_[i] += kEma * (nis - nisEma_[i]);
        signEma_[i] += kEma * ((stats.innovation[k] > 0 ? 1.0 : -1.0) - signEma_[i]);
        lastOfferMs_[i] = in.timeMs;
    }
    int disagree = 0;
    bool longSide = false;
    for (int i = 0; i < sensorCount_; i++) {
        bool recent = in.timeMs - lastOfferMs_[i] <= 200;
        if (!recent || nisEma_[i] <= tuning_.lostNis) continue;
        disagree++;
        if (signEma_[i] > 0.7) longSide = true;
    }
    bool lostNow = disagree >= std::max(1, tuning_.lostMinSensors) || (tuning_.lostOnLongReads && longSide);
    if (lostNow && !lostActive_) lostSinceMs_ = in.timeMs;
    lostActive_ = lostNow;
    if (lostNow && in.timeMs - lostSinceMs_ >= (std::uint32_t)tuning_.lostMs) {
        ukf_.inflate(tuning_.lostPositionInflation, tuning_.lostHeadingInflation);
        for (int i = 0; i < kMaxSensors; i++) nisEma_[i] = signEma_[i] = 0;
        lostActive_ = false;
        report_.recovered = true;
    }
}

} // namespace loc
