/*
 * The math inside the position tracker (UKF).
 * The grid-of-numbers math is written by hand instead of using a math library: the biggest grid
 * is only 8 by 8, and this keeps the robot's program small with nothing extra to install.
 */

#include "localization/ukf.hpp"

#include <algorithm>
#include <cmath>

namespace loc {
namespace {

/* A math step that "takes the square root" of a grid of numbers (called a Cholesky split).
   The tracker needs it to spread its test guesses out by the right amount.
   Gives back false if the grid is broken (for example, it says the robot is "less than 0% unsure"). */
template <int S> bool cholesky(const double (&A)[S][S], double (&L)[S][S], int n) {
    for (int i = 0; i < n; i++) {
        for (int j = 0; j <= i; j++) {
            double sum = A[i][j];
            for (int k = 0; k < j; k++) sum -= L[i][k] * L[j][k];
            if (i == j) {
                if (!(sum > 0)) return false;
                L[i][i] = std::sqrt(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
        for (int j = i + 1; j < n; j++) L[i][j] = 0;
    }
    return true;
}

/* Repairs a grid of "how unsure" numbers so the math above can't fail. Tiny rounding errors can
   break it, so this makes both halves of the grid match, then adds the smallest bit of extra
   doubt that fixes it (starting very tiny and growing 10x each try, up to 30 tries).
   Does the same job as _ensure_positive_definite in the Python version. Also hands back the
   "square root" so the caller doesn't have to work it out again. */
template <int S> void makePositiveDefinite(double (&A)[S][S], int n, double (&L)[S][S]) {
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) A[i][j] = A[j][i] = 0.5 * (A[i][j] + A[j][i]);
    double add = 1e-9;
    for (int tries = 0; tries < 30 && !cholesky(A, L, n); tries++) {
        for (int i = 0; i < n; i++) A[i][i] += add;
        add *= 10;
    }
}

/* Same repair as above, for when the caller doesn't need the "square root" back. */
template <int S> void makePositiveDefinite(double (&A)[S][S], int n) {
    double L[S][S];
    makePositiveDefinite(A, n, L);
}

/* Averages a list of angles the right way. A plain average breaks near the wrap point
   (averaging 359 and 1 degrees should give 0, not 180). Some angles can count more than others.
   If the angles cancel out completely, it just gives back the first one. */
double circularMean(const double* angles, const double* weights, int count) {
    double s = 0, c = 0;
    for (int i = 0; i < count; i++) {
        s += weights[i] * std::sin(angles[i]);
        c += weights[i] * std::cos(angles[i]);
    }
    if (std::fabs(s) < 1e-15 && std::fabs(c) < 1e-15) return angles[0];
    return std::atan2(s, c);
}

} // namespace

/* Sets up the filter. It tracks 3 numbers (x, y, angle), or 5 if it's also learning the wheel
   size errors. It works out how spread out the test guesses should be and how much each one
   counts when they're averaged back together (with a safety limit so the math never divides by
   almost zero). It starts out fairly unsure of everything. */
Ukf::Ukf(const Params& params) : p_(params) {
    n_ = p_.estimateScale ? 5 : 3;
    ns_ = 2 * n_ + 1;
    lambda_ = p_.alpha * p_.alpha * (n_ + p_.kappa) - n_;
    if (n_ + lambda_ < 1e-3) lambda_ = 1e-3 - n_;
    for (int i = 0; i < ns_; i++) wm_[i] = wc_[i] = 1.0 / (2.0 * (n_ + lambda_));
    wm_[0] = lambda_ / (n_ + lambda_);
    wc_[0] = lambda_ / (n_ + lambda_) + (1.0 - p_.alpha * p_.alpha + p_.beta);
    for (int i = 0; i < kMaxState; i++) P_[i][i] = 1;
    resetScale();
}

/* Saves where each distance sensor sits on the robot (up to the max the filter can handle). */
void Ukf::setMounts(const BodyMount* mounts, int count) {
    mountCount_ = std::min(count, kMaxChannels);
    for (int i = 0; i < mountCount_; i++) mounts_[i] = mounts[i];
}

/* Puts the robot at a new x, y and angle, with the given amount of doubt about each.
   The wheel size guesses are kept, but any link between them and the old position is forgotten. */
void Ukf::reset(double x, double y, double theta, const double P[3][3]) {
    x_[0] = x;
    x_[1] = y;
    x_[2] = normalizeAngle(theta);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < n_; j++) {
            P_[i][j] = j < 3 ? P[i][j] : 0;
            P_[j][i] = P_[i][j];
        }
    makePositiveDefinite(P_, n_);
    clampState();
}

/* Sets both wheel size guesses back to "no error" and resets how unsure it is about them
   to the starting amount. Does nothing if wheel size learning is off. */
void Ukf::resetScale() {
    double v = p_.scaleSigma * p_.scaleSigma;
    for (int i = 3; i < n_; i++) {
        x_[i] = 0;
        for (int j = 0; j < n_; j++) P_[i][j] = P_[j][i] = 0;
        P_[i][i] = std::max(v, 1e-12);
    }
}

/* Keeps the guess sensible: x and y can't go past the walls (minus half the robot), and the
   wheel size guesses can't go past their limit. */
void Ukf::clampState() {
    x_[0] = std::clamp(x_[0], -p_.positionBound, p_.positionBound);
    x_[1] = std::clamp(x_[1], -p_.positionBound, p_.positionBound);
    for (int i = 3; i < n_; i++) x_[i] = std::clamp(x_[i], -p_.scaleBound, p_.scaleBound);
}

/* Makes a handful of test guesses spread around the current guess: the guess itself, plus pairs
   pushed out in each direction. The more unsure the filter is, the farther out they go. Running
   all of them through the math and seeing where they land shows how the guess and its doubt change. */
void Ukf::sigmaPoints(double out[kMaxSigma][kMaxState]) const {
    double A[kMaxState][kMaxState], L[kMaxState][kMaxState];
    for (int i = 0; i < n_; i++)
        for (int j = 0; j < n_; j++) A[i][j] = (n_ + lambda_) * P_[i][j];
    makePositiveDefinite(A, n_, L);
    for (int k = 0; k < n_; k++) out[0][k] = x_[k];
    for (int i = 0; i < n_; i++) {
        for (int k = 0; k < n_; k++) {
            out[i + 1][k] = x_[k] + L[k][i];
            out[i + 1 + n_][k] = x_[k] - L[k][i];
        }
    }
}

/* Works out what one distance sensor should read if the robot were at "pose".
   If the cone-shaped beam setting is on, it shortens the answer for slanted hits, since the
   edge of the cone touches the wall first. */
RayHit Ukf::expected(const double pose[3], int mount) const {
    RayHit hit = raycast(pose[0], pose[1], pose[2], mounts_[mount], p_.fieldHalf);
    if (p_.beamHalfAngleRad > 0)
        hit.distance *= std::cos(hit.incidence) / std::cos(std::max(0.0, hit.incidence - p_.beamHalfAngleRad));
    return hit;
}

/* Same as expected(), but for a reading taken a moment ago: first works out where the robot was
   back then, then asks what the sensor should have read from there. */
RayHit Ukf::expectedFrom(const double pose[3], const double back[3], int mount) const {
    if (back[0] == 0 && back[1] == 0 && back[2] == 0) return expected(pose, mount);
    double then[3];
    composeBack(pose, back, then);
    return expected(then, mount);
}

/* Moves the guess forward by one loop of tracking wheel and IMU movement, and gets a bit less sure.
   Steps:
     1. Make test guesses spread around the current guess.
     2. Move each one by how far the wheels rolled and the IMU turned. The move is treated as a
        smooth curve, not a straight line, since the robot can turn while driving (matters in fast
        turns). Each test guess uses its own wheel size error. A wheel that isn't at the robot's
        center gets dragged sideways when the robot turns; that part is just geometry, not real
        rolling, so it's taken out and isn't affected by wheel size.
     3. Average the test guesses back together to get the new guess (angles averaged the safe way),
        and measure how spread out they are to get the new doubt.
     4. Add this loop's extra doubt. It's set as "forward" and "sideways" doubt (they differ for a
        robot), then turned to match the direction the robot was facing.
     5. Keep the guess inside the field. */
void Ukf::predict(const OdomStep& step) {
    double X[kMaxSigma][kMaxState];
    sigmaPoints(X);

    double dTheta = step.dTheta;
    double a, b;
    if (std::fabs(dTheta) < 1e-4) {
        a = 1 - dTheta * dTheta / 6;
        b = dTheta / 2;
    } else {
        a = std::sin(dTheta) / dTheta;
        b = (1 - std::cos(dTheta)) / dTheta;
    }

    double angles[kMaxSigma];
    for (int i = 0; i < ns_; i++) {
        double sv = n_ > 3 ? X[i][3] : 0, sh = n_ > 4 ? X[i][4] : 0;
        double forward = step.vertical / (1 + sv) - step.verticalRight * dTheta;
        double lateral = step.horizontal / (1 + sh) - step.horizontalForward * dTheta;
        double localX = a * forward - b * lateral;
        double localY = b * forward + a * lateral;

        double theta = normalizeAngle(X[i][2]);
        double c = std::cos(theta), s = std::sin(theta);
        X[i][0] += c * localX - s * localY;
        X[i][1] += s * localX + c * localY;
        X[i][2] = normalizeAngle(theta + dTheta);
        angles[i] = X[i][2];
    }

    double mean[kMaxState] = {};
    mean[2] = circularMean(angles, wm_, ns_);
    for (int i = 0; i < ns_; i++)
        for (int k = 0; k < n_; k++)
            if (k != 2) mean[k] += wm_[i] * X[i][k];

    double P[kMaxState][kMaxState] = {};
    for (int i = 0; i < ns_; i++) {
        double d[kMaxState];
        for (int k = 0; k < n_; k++) d[k] = X[i][k] - mean[k];
        d[2] = normalizeAngle(X[i][2] - mean[2]);
        for (int r = 0; r < n_; r++)
            for (int c = 0; c < n_; c++) P[r][c] += wc_[i] * d[r] * d[c];
    }

    double c = std::cos(x_[2]), s = std::sin(x_[2]);
    double vf = std::max(step.sigmaForward * step.sigmaForward, 1e-12);
    double vl = std::max(step.sigmaLateral * step.sigmaLateral, 1e-12);
    P[0][0] += c * c * vf + s * s * vl;
    P[1][1] += s * s * vf + c * c * vl;
    P[0][1] += c * s * (vf - vl);
    P[1][0] += c * s * (vf - vl);
    P[2][2] += std::max(step.sigmaTheta * step.sigmaTheta, 1e-12);
    for (int k = 3; k < n_; k++) P[k][k] += std::max(step.scaleVar, 1e-14);
    makePositiveDefinite(P, n_);

    for (int k = 0; k < n_; k++) x_[k] = mean[k];
    for (int r = 0; r < n_; r++)
        for (int c2 = 0; c2 < n_; c2++) P_[r][c2] = P[r][c2];
    clampState();
}

/* Checks the guess against a batch of distance readings and nudges it toward what they say.
   Steps:
     1. Skip readings whose beam would hit the wall too slanted (the V5 sensor's cone reads short
        then). This is decided from the current guess, before the slow math. Readings that are a
        bit slanted are kept but trusted less.
     2. Make test guesses spread around the current guess, and work out what each sensor would
        read from each one. That shows what reading to expect and how unsure that expectation is.
     3. Throw out readings that are too surprising, each one judged on its own. It's stricter
        about readings that are too SHORT, because something between the sensor and the wall
        (a robot, a game piece) makes a reading short. Too LONG is only thrown out if it's very
        far off, since nothing in the way can cause that.
     4. For the readings that are left, nudge the guess. How far it moves depends on how much it
        trusts the sensors compared to its own guess. Then it becomes more sure of itself.
   Gives back a summary of what happened to each reading. */
UpdateStats Ukf::update(const Measurement* z, int count) {
    UpdateStats stats;
    count = std::min(count, kMaxChannels);
    stats.offered = count;
    if (count == 0) return stats;

    int active[kMaxChannels];
    double sigmaOf[kMaxChannels]; /* how much each kept reading is trusted, after the slant penalty */
    int m = 0;
    for (int j = 0; j < count; j++) {
        RayHit hit = expectedFrom(x_, z[j].back, z[j].mount);
        stats.predicted[j] = hit.distance;
        if (hit.incidence > p_.maxIncidenceRad) {
            stats.verdict[j] = Verdict::Steep;
            stats.steep++;
        } else {
            double penalty = 1 + p_.angleSigmaGain * (1 / std::cos(hit.incidence) - 1);
            sigmaOf[m] = z[j].sigma * penalty;
            active[m++] = j;
        }
    }
    if (m == 0) return stats;

    double X[kMaxSigma][kMaxState];
    sigmaPoints(X);

    double Z[kMaxSigma][kMaxChannels];
    for (int i = 0; i < ns_; i++)
        for (int k = 0; k < m; k++) Z[i][k] = expectedFrom(X[i], z[active[k]].back, z[active[k]].mount).distance;

    double zMean[kMaxChannels] = {};
    for (int i = 0; i < ns_; i++)
        for (int k = 0; k < m; k++) zMean[k] += wm_[i] * Z[i][k];

    double Pzz[kMaxChannels][kMaxChannels] = {};
    double Pxz[kMaxState][kMaxChannels] = {};
    for (int i = 0; i < ns_; i++) {
        double dx[kMaxState];
        for (int k = 0; k < n_; k++) dx[k] = X[i][k] - x_[k];
        dx[2] = normalizeAngle(X[i][2] - x_[2]);
        double dz[kMaxChannels];
        for (int k = 0; k < m; k++) dz[k] = Z[i][k] - zMean[k];
        for (int r = 0; r < m; r++)
            for (int c = 0; c < m; c++) Pzz[r][c] += wc_[i] * dz[r] * dz[c];
        for (int r = 0; r < n_; r++)
            for (int c = 0; c < m; c++) Pxz[r][c] += wc_[i] * dx[r] * dz[c];
    }
    for (int k = 0; k < m; k++) Pzz[k][k] += std::max(sigmaOf[k] * sigmaOf[k], 1e-4);
    makePositiveDefinite(Pzz, m);

    double innovation[kMaxChannels];
    int keep[kMaxChannels];
    int k2 = 0;
    for (int k = 0; k < m; k++) {
        int j = active[k];
        innovation[k] = z[j].range - zMean[k];
        stats.innovation[j] = innovation[k];
        stats.nis[j] = innovation[k] * innovation[k] / Pzz[k][k];
        double gate = innovation[k] < 0 ? p_.gateSigmas : p_.gateLongSigmas;
        if (gate > 0 && stats.nis[j] > gate * gate) {
            stats.verdict[j] = Verdict::Gated;
            stats.gated++;
        } else {
            stats.verdict[j] = Verdict::Used;
            stats.used++;
            keep[k2++] = k;
        }
    }
    if (k2 == 0) return stats;

    double S[kMaxChannels][kMaxChannels], L[kMaxChannels][kMaxChannels];
    for (int r = 0; r < k2; r++)
        for (int c = 0; c < k2; c++) S[r][c] = Pzz[keep[r]][keep[c]];
    makePositiveDefinite(S, k2, L);

    /* Works out how hard to nudge the guess for each reading. Done with the "square root" from
       above instead of a direct division of grids, which is safer with rounding errors. */
    double K[kMaxState][kMaxChannels];
    for (int r = 0; r < n_; r++) {
        double y[kMaxChannels];
        for (int i = 0; i < k2; i++) {
            double sum = Pxz[r][keep[i]];
            for (int j = 0; j < i; j++) sum -= L[i][j] * y[j];
            y[i] = sum / L[i][i];
        }
        for (int i = k2 - 1; i >= 0; i--) {
            double sum = y[i];
            for (int j = i + 1; j < k2; j++) sum -= L[j][i] * K[r][j];
            K[r][i] = sum / L[i][i];
        }
    }

    for (int r = 0; r < n_; r++)
        for (int i = 0; i < k2; i++) x_[r] += K[r][i] * innovation[keep[i]];
    x_[2] = normalizeAngle(x_[2]);
    clampState();

    double KS[kMaxState][kMaxChannels] = {};
    for (int r = 0; r < n_; r++)
        for (int c = 0; c < k2; c++)
            for (int i = 0; i < k2; i++) KS[r][c] += K[r][i] * S[i][c];
    for (int r = 0; r < n_; r++)
        for (int c = 0; c < n_; c++)
            for (int i = 0; i < k2; i++) P_[r][c] -= KS[r][i] * K[c][i];
    makePositiveDefinite(P_, n_);
    return stats;
}

/* Makes sure the filter is never more sure of x or y than "sigma" inches. If it has gotten too
   sure, its doubt about x (or y) is raised back up to that amount, keeping its links to the other
   numbers in step. This keeps a parked robot from becoming so confident it ignores a real bump. */
void Ukf::floorPosition(double sigma) {
    double v = sigma * sigma;
    for (int i = 0; i < 2; i++) {
        if (P_[i][i] >= v) continue;
        double f = std::sqrt(v / std::max(P_[i][i], 1e-12));
        for (int k = 0; k < n_; k++) {
            P_[i][k] *= f;
            P_[k][i] *= f;
        }
    }
}

/* Makes the filter less sure of where it is: its doubt about x and y is multiplied by
   positionFactor, and about heading by headingFactor. Used when the tracker thinks it's lost,
   so the distance sensors can pull it back to the right spot. */
void Ukf::inflate(double positionFactor, double headingFactor) {
    double f[kMaxState];
    for (int i = 0; i < n_; i++) f[i] = 1;
    f[0] = f[1] = std::sqrt(positionFactor);
    f[2] = std::sqrt(headingFactor);
    for (int r = 0; r < n_; r++)
        for (int c = 0; c < n_; c++) P_[r][c] *= f[r] * f[c];
}

} // namespace loc
