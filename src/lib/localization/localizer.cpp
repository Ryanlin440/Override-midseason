#include "localization/localizer.hpp"

#include <algorithm>
#include <cmath>

namespace loc {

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

Ukf::Params Localizer::filterParams(const RobotConfig& robot, const Tuning& tuning) {
    Ukf::Params p;
    p.alpha = tuning.alpha;
    p.beta = tuning.beta;
    p.kappa = tuning.kappa;
    p.fieldHalf = robot.fieldHalf;
    // The center can't get closer to a wall than half the robot's narrower side.
    p.positionBound = robot.fieldHalf - 0.5 * std::min(robot.robotWidth, robot.robotLength);
    p.gateSigmas = tuning.gateSigmas;
    p.maxIncidenceRad = degToRad(tuning.maxIncidenceDeg);
    p.beamHalfAngleRad = degToRad(tuning.beamHalfAngleDeg);
    p.angleSigmaGain = tuning.angleSigmaGain;
    return p;
}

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

void Localizer::reset(double x, double y, double headingDeg, double positionSigma, double headingSigmaDeg) {
    double ps = positionSigma * positionSigma;
    double hs = degToRad(headingSigmaDeg) * degToRad(headingSigmaDeg);
    double P[3][3] = {{ps, 0, 0}, {0, ps, 0}, {0, 0, hs}};
    ukf_.reset(x, y, headingToTheta(headingDeg), P);
    for (int i = 0; i < kMaxSensors; i++) gatedRun_[i] = false;
}

void Localizer::step(const RawInputs& in) {
    report_ = StepReport();
    if (!havePrev_) {
        // First call: nothing to diff against yet.
        prev_ = in;
        havePrev_ = true;
        for (int i = 0; i < sensorCount_; i++) report_.status[i] = SensorStatus::Waiting;
        return;
    }

    double dt = (in.timeMs - prev_.timeMs) / 1000.0;
    if (!(dt > 0)) dt = robot_.loopMs / 1000.0;

    // ---------------------------------------------------------------- predict
    double dV = in.verticalInches - prev_.verticalInches;
    double dH = in.horizontalInches - prev_.horizontalInches;
    double dRot = in.imuRotationDeg - prev_.imuRotationDeg;
    // A jump no drivetrain can make in one loop means something re-zeroed the sensors
    // (chassis.calibrate(), imu.reset()). Treat it as no motion and carry on from the new zero.
    if (!std::isfinite(dV) || std::fabs(dV) > 20) dV = 0;
    if (!std::isfinite(dH) || std::fabs(dH) > 20) dH = 0;
    if (!std::isfinite(dRot) || std::fabs(dRot) > 90) dRot = 0;

    double dTheta = -degToRad(dRot); // IMU is clockwise degrees, filter is counterclockwise radians
    double vRight = robot_.odom.verticalWheelRight;
    double hForward = robot_.odom.horizontalWheelForward;
    double hLeft = -dH; // horizontal wheel counts up moving right

    // A wheel off the center of rotation gets swept along when the robot turns:
    //   vertical wheel reads   forward + verticalWheelRight * dTheta
    //   horizontal wheel reads lateral + horizontalWheelForward * dTheta   (lateral = +left)
    // Take that back out to get how the chassis itself moved.
    double forward = dV - vRight * dTheta;
    double lateral = hLeft - hForward * dTheta;

    // Noise grows with motion, not time: a wheel that isn't turning makes no error. Variance is
    // proportional to distance so the total doesn't depend on how often this runs. The offset
    // correction above multiplies the IMU's error by the wheel offsets, so that's added too.
    double drift = degToRad(tuning_.imuDriftDegPerSqrtS);
    double varTurn = tuning_.imuVarPerRad * std::fabs(dTheta);
    double varTheta = varTurn + drift * drift * dt;
    double floor2 = tuning_.wheelFloorSigma * tuning_.wheelFloorSigma;
    double varSpin = tuning_.wheelVarPerRad * std::fabs(dTheta); // tracking wheels skid on fast spins
    double varForward = tuning_.wheelVarPerInch * std::fabs(dV) + floor2 + vRight * vRight * varTurn + varSpin;
    double varLateral = tuning_.wheelVarPerInch * std::fabs(dH) + floor2 + hForward * hForward * varTurn + varSpin;
    double before[3] = {ukf_.state()[0], ukf_.state()[1], ukf_.state()[2]};
    ukf_.predict(forward, lateral, dTheta, std::sqrt(varForward), std::sqrt(varLateral), std::sqrt(varTheta));
    const double predicted[3] = {ukf_.state()[0], ukf_.state()[1], ukf_.state()[2]};

    // Speed gate. Smoothed over ~50 ms so one noisy step doesn't open or close it.
    constexpr double kSmooth = 0.2;
    speedEma_ += kSmooth * (std::hypot(forward, lateral) / dt - speedEma_);
    turnEma_ += kSmooth * (std::fabs(dRot) / dt - turnEma_);
    bool turning = turnEma_ > tuning_.maxTurnRateDegPerS;
    bool slowNow = speedEma_ <= tuning_.maxSpeedInPerS && !turning;
    if (slowNow && !slow_) slowSinceMs_ = in.timeMs;
    slow_ = slowNow;
    bool settled = slow_ && in.timeMs - slowSinceMs_ >= (std::uint32_t)tuning_.settleMs;
    report_.turnRateDegPerS = turnEma_;
    report_.speedInPerS = speedEma_;
    report_.settled = settled;

    // ----------------------------------------------------------------- update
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
        if (everUsed_[i] && in.timeMs - lastUsedMs_[i] < (std::uint32_t)tuning_.sensorPeriodMs) {
            report_.status[i] = SensorStatus::Waiting;
            continue;
        }
        if (!settled) {
            report_.status[i] = turning ? SensorStatus::Turning : SensorStatus::Moving;
            continue;
        }

        double sigma = std::max(tuning_.distSigmaMin, tuning_.distSigmaFrac * inches);
        if (tuning_.lagCorrection) {
            // The reading is on average half a refresh old (plus any internal lag). Driving at the
            // wall at 60 in/s that's about 1 in, and turning it sweeps the beam along the wall.
            // Shift it to now using how fast this sensor's expected reading changed over the last
            // step (covers driving and turning), and count the unknown part of the age as extra
            // noise (uniform over one refresh period: variance = (rate*T)^2 / 12).
            double rangeRate = (ukf_.expected(ukf_.state(), i).distance - ukf_.expected(before, i).distance) / dt;
            rangeRate = std::clamp(rangeRate, -300.0, 300.0); // the beam jumped to another wall
            double period = tuning_.sensorPeriodMs / 1000.0;
            double meanAge = 0.5 * period + tuning_.sensorLatencyMs / 1000.0;
            inches += rangeRate * meanAge;
            double ageNoise = rangeRate * period;
            sigma = std::sqrt(sigma * sigma + ageNoise * ageNoise / 12.0);
        }
        z[count] = {i, inches, sigma};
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
        switch (stats.verdict[k]) {
            case Verdict::Used: report_.status[i] = SensorStatus::Used; break;
            case Verdict::Gated: report_.status[i] = SensorStatus::Gated; break;
            case Verdict::Steep: report_.status[i] = SensorStatus::Steep; break;
        }
    }
    report_.used = stats.used;
    // how far the distance sensors moved the pose this step (LemLib units; heading + = clockwise)
    report_.corrX = ukf_.state()[0] - predicted[0];
    report_.corrY = ukf_.state()[1] - predicted[1];
    report_.corrHeadingDeg = -radToDeg(normalizeAngle(ukf_.state()[2] - predicted[2]));

    // Lost-filter recovery. A reading that's gated once is probably something in the way. If
    // several sensors keep getting gated for lostMs at the same time, the filter is probably the
    // one that's wrong, and a plain gate would reject the truth forever, so widen the uncertainty
    // and let it re-lock. One sensor on its own is NOT enough: in autos a lone disagreeing sensor
    // was almost always looking at a goal or stack, and giving in to it jumped the pose 8 in.
    int lostSensors = 0;
    for (int k = 0; k < count; k++) {
        int i = sensorOf[k];
        if (stats.verdict[k] == Verdict::Used) {
            gatedRun_[i] = false;
        } else if (stats.verdict[k] == Verdict::Gated) {
            // a gap (sensor lost the wall for a while) starts the count over
            if (!gatedRun_[i] || in.timeMs - lastGatedMs_[i] > 200) {
                gatedRun_[i] = true;
                gatedSinceMs_[i] = in.timeMs;
            }
            lastGatedMs_[i] = in.timeMs;
        }
    }
    for (int i = 0; i < sensorCount_; i++) {
        bool stillGated = gatedRun_[i] && in.timeMs - lastGatedMs_[i] <= 200;
        if (stillGated && in.timeMs - gatedSinceMs_[i] >= (std::uint32_t)tuning_.lostMs) lostSensors++;
    }
    report_.recovered = lostSensors >= std::max(1, tuning_.lostMinSensors);
    if (report_.recovered) {
        ukf_.inflate(tuning_.lostPositionInflation, tuning_.lostHeadingInflation);
        for (int i = 0; i < sensorCount_; i++) gatedRun_[i] = false;
    }

    prev_ = in;
}

} // namespace loc
