#include "slam/ekf_slam.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iostream>

namespace slam {

namespace {

constexpr double kHistoryTimeEps = 1e-9;

void symmetrize(Matrix12& P) {
    P = 0.5 * (P + P.transpose());
}

bool computeKalmanGain(const Eigen::Matrix<double, 3, 12>& H,
                       const Matrix12& P, const Matrix3& R,
                       Eigen::Matrix<double, 12, 3>& K) {
    Matrix3 S = H * P * H.transpose() + R;
    S = 0.5 * (S + S.transpose());
    if (!S.allFinite()) return false;

    Eigen::LDLT<Matrix3> ldlt(S);
    if (ldlt.info() != Eigen::Success) return false;
    const auto diag = ldlt.vectorD();
    for (int i = 0; i < 3; ++i) {
        if (!(diag(i) > 0.0) || !std::isfinite(diag(i))) return false;
    }

    const Eigen::Matrix<double, 3, 12> HP = H * P;
    const Eigen::Matrix<double, 3, 12> X = ldlt.solve(HP);
    if (!X.allFinite()) return false;
    K = X.transpose();
    return true;
}

Matrix12 covarianceResetJacobian(const Vector6& dxi_cw,
                                 const Vector6& dxi_mc) {
    Matrix12 G = Matrix12::Zero();
    G.topLeftCorner<6, 6>() = SE3::leftJacobian(-dxi_cw);
    G.bottomRightCorner<6, 6>() = SE3::leftJacobian(-dxi_mc);
    return G;
}

bool isPositiveSemidefinite(const Matrix12& P) {
    const Matrix12 Psym = 0.5 * (P + P.transpose());
    Eigen::SelfAdjointEigenSolver<Matrix12> eig(Psym);
    if (eig.info() != Eigen::Success) return false;
    const double max_eig = eig.eigenvalues().maxCoeff();
    const double min_eig = eig.eigenvalues().minCoeff();
    return min_eig >= -1e-9 * std::max(1.0, std::abs(max_eig));
}

void warnIfNotPsd(const Matrix12& P, const char* where) {
    if (isPositiveSemidefinite(P)) return;
    static int warnings = 0;
    if (warnings++ < 5) {
        Eigen::SelfAdjointEigenSolver<Matrix12> eig(
            0.5 * (P + P.transpose()));
        std::cerr << "[EKFSLAM] warning: P is not PSD after " << where
                  << " (min_eig=" << eig.eigenvalues().minCoeff() << ")\n";
    }
}

} // namespace

EKFSLAM::EKFSLAM() = default;

void EKFSLAM::init(const SE3& T_cw_init, const SE3& T_mc_init,
                   const Matrix12& P_init) {
    state_.T_cw = T_cw_init;
    state_.T_mc = T_mc_init;
    state_.P = P_init;
    symmetrize(state_.P);
    prev_pose_set_ = false;
    history_enabled_ = false;
    history_.clear();
    delayed_stats_ = EKFDelayedStats{};
    last_history_timestamp_ = 0.0;
}

void EKFSLAM::init(const SE3& T_cw_init, const SE3& T_mc_init,
                   const Matrix12& P_init, double timestamp) {
    init(T_cw_init, T_mc_init, P_init);
    history_enabled_ = true;
    last_history_timestamp_ = timestamp;
    HistoryEntry entry;
    entry.timestamp = timestamp;
    entry.T_cw = state_.T_cw;
    entry.T_mc = state_.T_mc;
    entry.P = state_.P;
    entry.has_prev_char = false;
    history_.push_back(entry);
}

void EKFSLAM::setHistoryEnabled(bool enabled, double timestamp) {
    history_enabled_ = enabled;
    history_.clear();
    if (!enabled) return;
    last_history_timestamp_ = timestamp;
    HistoryEntry entry;
    entry.timestamp = timestamp;
    entry.T_cw = state_.T_cw;
    entry.T_mc = state_.T_mc;
    entry.P = state_.P;
    entry.has_prev_char = false;
    history_.push_back(entry);
}

void EKFSLAM::setHistoryLimits(int max_entries, double max_age_seconds,
                               double max_alignment_error_seconds) {
    max_history_entries_ = std::max(2, max_entries);
    max_history_age_sec_ = std::max(0.0, max_age_seconds);
    max_alignment_error_sec_ =
        std::max(0.0, max_alignment_error_seconds);
    pruneHistory();
}

void EKFSLAM::clearHistory() {
    history_.clear();
    last_history_timestamp_ = 0.0;
}

double EKFSLAM::historyStartTime() const {
    return history_.empty() ? 0.0 : history_.front().timestamp;
}

double EKFSLAM::historyEndTime() const {
    return history_.empty() ? 0.0 : history_.back().timestamp;
}

void EKFSLAM::setState(const SE3& T_cw, const SE3& T_mc, const Matrix12& P) {
    state_.T_cw = T_cw;
    state_.T_mc = T_mc;
    state_.P = P;
    symmetrize(state_.P);
    prev_pose_set_ = false;
    if (history_enabled_) {
        history_.clear();
        HistoryEntry entry;
        entry.timestamp = last_history_timestamp_;
        entry.T_cw = state_.T_cw;
        entry.T_mc = state_.T_mc;
        entry.P = state_.P;
        entry.has_prev_char = false;
        history_.push_back(entry);
    }
}

double EKFSLAM::wrapAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

MapObs EKFSLAM::observe(const SE3& T_mw) const {
    const Eigen::Vector3d t = T_mw.translation();
    const Eigen::Matrix3d R = T_mw.rotationMatrix();
    const double fx = R(0, 2);
    const double fz = R(2, 2);
    MapObs obs;
    obs << t(0), t(2), std::atan2(fx, fz);
    return obs;
}

void EKFSLAM::characterState(const SE3& T_cw, const SE3& T_mc,
                             double& x, double& z, double& yaw) {
    const SE3 T_mw = T_cw * T_mc;
    const Eigen::Vector3d t = T_mw.translation();
    const Eigen::Matrix3d R = T_mw.rotationMatrix();
    x = t(0);
    z = t(2);
    yaw = std::atan2(R(0, 2), R(2, 2));
}

Eigen::Matrix<double, 3, 12>
EKFSLAM::computeObsJacobian(const SE3& T_cw, const SE3& T_mc) const {
    const double eps = 1e-6;
    Eigen::Matrix<double, 3, 12> H;
    H.setZero();

    const MapObs r0 = observe(T_cw * T_mc);
    for (int i = 0; i < 6; ++i) {
        Vector6 dxi = Vector6::Zero();
        dxi(i) = eps;
        const MapObs rp = observe(T_cw * SE3::exp(dxi) * T_mc);
        MapObs diff = rp - r0;
        diff(2) = wrapAngle(diff(2));
        H.block<3, 1>(0, i) = diff / eps;
    }
    for (int i = 0; i < 6; ++i) {
        Vector6 dxi = Vector6::Zero();
        dxi(i) = eps;
        const MapObs rp = observe(T_cw * T_mc * SE3::exp(dxi));
        MapObs diff = rp - r0;
        diff(2) = wrapAngle(diff(2));
        H.block<3, 1>(0, 6 + i) = diff / eps;
    }
    return H;
}

Eigen::Vector3d EKFSLAM::odomPrediction(const SE3& T_cw,
                                        const SE3& T_mc) const {
    return odomPrediction(T_cw, T_mc, prev_x_, prev_z_, prev_yaw_);
}

Eigen::Vector3d EKFSLAM::odomPrediction(const SE3& T_cw, const SE3& T_mc,
                                        double prev_x, double prev_z,
                                        double prev_yaw) const {
    double x = 0.0, z = 0.0, yaw = 0.0;
    characterState(T_cw, T_mc, x, z, yaw);
    Eigen::Vector3d d;
    d << x - prev_x, z - prev_z, wrapAngle(yaw - prev_yaw);
    return d;
}

Eigen::Matrix<double, 3, 12>
EKFSLAM::computeOdomJacobian(const SE3& T_cw, const SE3& T_mc) const {
    return computeOdomJacobian(T_cw, T_mc, prev_x_, prev_z_, prev_yaw_);
}

Eigen::Matrix<double, 3, 12>
EKFSLAM::computeOdomJacobian(const SE3& T_cw, const SE3& T_mc,
                             double prev_x, double prev_z,
                             double prev_yaw) const {
    const double eps = 1e-6;
    Eigen::Matrix<double, 3, 12> H;
    H.setZero();

    const Eigen::Vector3d r0 =
        odomPrediction(T_cw, T_mc, prev_x, prev_z, prev_yaw);
    for (int i = 0; i < 6; ++i) {
        Vector6 dxi = Vector6::Zero();
        dxi(i) = eps;
        const Eigen::Vector3d rp =
            odomPrediction(T_cw * SE3::exp(dxi), T_mc, prev_x, prev_z,
                           prev_yaw);
        Eigen::Vector3d diff = rp - r0;
        diff(2) = wrapAngle(diff(2));
        H.block<3, 1>(0, i) = diff / eps;
    }
    for (int i = 0; i < 6; ++i) {
        Vector6 dxi = Vector6::Zero();
        dxi(i) = eps;
        const Eigen::Vector3d rp =
            odomPrediction(T_cw, T_mc * SE3::exp(dxi), prev_x, prev_z,
                           prev_yaw);
        Eigen::Vector3d diff = rp - r0;
        diff(2) = wrapAngle(diff(2));
        H.block<3, 1>(0, 6 + i) = diff / eps;
    }
    return H;
}

void EKFSLAM::propagateState(SE3& T_cw, SE3& T_mc, Matrix12& P,
                             const SE3& delta_T, const Matrix12& Q) const {
    (void)T_mc;
    T_cw = T_cw * delta_T;
    const Matrix6 ad = delta_T.inverse().Adj();
    Matrix12 F = Matrix12::Identity();
    F.topLeftCorner<6, 6>() = ad;
    P = F * P * F.transpose() + Q;
    symmetrize(P);
    warnIfNotPsd(P, "predict");
}

bool EKFSLAM::applyMapUpdate(SE3& T_cw, SE3& T_mc, Matrix12& P,
                             const MapObs& obs, const Matrix3& R) const {
    const MapObs pred = observe(T_cw * T_mc);
    MapObs r = obs - pred;
    r(2) = wrapAngle(r(2));

    const Eigen::Matrix<double, 3, 12> H = computeObsJacobian(T_cw, T_mc);
    Eigen::Matrix<double, 12, 3> K;
    if (!computeKalmanGain(H, P, R, K)) {
        std::cerr << "[EKFSLAM] update skipped: S not positive definite\n";
        return false;
    }

    const Eigen::Matrix<double, 12, 1> dxi = K * r;
    const Vector6 dxi_cw = dxi.head<6>();
    const Vector6 dxi_mc = dxi.tail<6>();
    T_cw = T_cw * SE3::exp(dxi_cw);
    T_mc = T_mc * SE3::exp(dxi_mc);

    const Matrix12 I = Matrix12::Identity();
    const Matrix12 IKH = I - K * H;
    P = IKH * P * IKH.transpose() + K * R * K.transpose();
    const Matrix12 G = covarianceResetJacobian(dxi_cw, dxi_mc);
    P = G * P * G.transpose();
    symmetrize(P);
    warnIfNotPsd(P, "update");
    return true;
}

bool EKFSLAM::applyOdomUpdate(SE3& T_cw, SE3& T_mc, Matrix12& P,
                              const Eigen::Vector3d& delta_world,
                              const Matrix3& R, double prev_x,
                              double prev_z, double prev_yaw) const {
    Eigen::Vector3d r =
        delta_world - odomPrediction(T_cw, T_mc, prev_x, prev_z, prev_yaw);
    r(2) = wrapAngle(r(2));

    const Eigen::Matrix<double, 3, 12> H =
        computeOdomJacobian(T_cw, T_mc, prev_x, prev_z, prev_yaw);
    Eigen::Matrix<double, 12, 3> K;
    if (!computeKalmanGain(H, P, R, K)) {
        std::cerr << "[EKFSLAM] updateMinimapOdom skipped: S not positive "
                     "definite\n";
        return false;
    }

    const Eigen::Matrix<double, 12, 1> dxi = K * r;
    const Vector6 dxi_cw = dxi.head<6>();
    const Vector6 dxi_mc = dxi.tail<6>();
    T_cw = T_cw * SE3::exp(dxi_cw);
    T_mc = T_mc * SE3::exp(dxi_mc);

    const Matrix12 I = Matrix12::Identity();
    const Matrix12 IKH = I - K * H;
    P = IKH * P * IKH.transpose() + K * R * K.transpose();
    const Matrix12 G = covarianceResetJacobian(dxi_cw, dxi_mc);
    P = G * P * G.transpose();
    symmetrize(P);
    warnIfNotPsd(P, "updateMinimapOdom");
    return true;
}

void EKFSLAM::retargetOdomReference() {
    characterState(state_.T_cw, state_.T_mc, prev_x_, prev_z_, prev_yaw_);
    prev_pose_set_ = true;
}

void EKFSLAM::syncCurrentToHistoryBack() {
    if (history_.empty()) return;
    HistoryEntry& entry = history_.back();
    entry.T_cw = state_.T_cw;
    entry.T_mc = state_.T_mc;
    entry.P = state_.P;
}

void EKFSLAM::pruneHistory() {
    if (history_.empty()) return;
    bool removed = false;
    while ((int)history_.size() > max_history_entries_ ||
           (max_history_age_sec_ > 0.0 && history_.size() > 1 &&
            history_.back().timestamp - history_.front().timestamp >
                max_history_age_sec_)) {
        history_.pop_front();
        ++delayed_stats_.pruned_entries;
        removed = true;
    }
    if (removed && !history_.empty()) {
        history_.front().has_prev_char = false;
    }
}

void EKFSLAM::predict(const SE3& delta_T, const Matrix12& Q) {
    if (history_enabled_) {
        const double timestamp =
            history_.empty()
                ? last_history_timestamp_
                : history_.back().timestamp + implicit_dt_;
        predict(delta_T, Q, timestamp);
        return;
    }

    if (!prev_pose_set_) {
        characterState(state_.T_cw, state_.T_mc, prev_x_, prev_z_, prev_yaw_);
        prev_pose_set_ = true;
    }
    propagateState(state_.T_cw, state_.T_mc, state_.P, delta_T, Q);
}

bool EKFSLAM::predict(const SE3& delta_T, const Matrix12& Q,
                      double timestamp) {
    if (!std::isfinite(timestamp)) return false;
    if (history_enabled_ && !history_.empty() &&
        timestamp <= history_.back().timestamp + kHistoryTimeEps) {
        return false;
    }

    double pre_x = 0.0, pre_z = 0.0, pre_yaw = 0.0;
    characterState(state_.T_cw, state_.T_mc, pre_x, pre_z, pre_yaw);
    if (!prev_pose_set_) {
        prev_x_ = pre_x;
        prev_z_ = pre_z;
        prev_yaw_ = pre_yaw;
        prev_pose_set_ = true;
    }

    propagateState(state_.T_cw, state_.T_mc, state_.P, delta_T, Q);
    if (!history_enabled_) history_enabled_ = true;

    HistoryEntry entry;
    entry.timestamp = timestamp;
    entry.T_cw = state_.T_cw;
    entry.T_mc = state_.T_mc;
    entry.P = state_.P;
    entry.delta_from_prev = delta_T;
    entry.Q_from_prev = Q;
    entry.has_prev_char = !history_.empty();
    entry.prev_char_x = pre_x;
    entry.prev_char_z = pre_z;
    entry.prev_char_yaw = pre_yaw;
    history_.push_back(entry);
    last_history_timestamp_ = timestamp;
    pruneHistory();
    return true;
}

void EKFSLAM::updateMinimapOdom(const Eigen::Vector3d& delta_world,
                                const Matrix3& R) {
    if (!prev_pose_set_) return;
    const double used_x = prev_x_;
    const double used_z = prev_z_;
    const double used_yaw = prev_yaw_;
    if (!applyOdomUpdate(state_.T_cw, state_.T_mc, state_.P, delta_world, R,
                         used_x, used_z, used_yaw)) {
        return;
    }
    retargetOdomReference();

    if (history_enabled_ && !history_.empty()) {
        HistoryEntry& entry = history_.back();
        entry.has_prev_char = true;
        entry.prev_char_x = used_x;
        entry.prev_char_z = used_z;
        entry.prev_char_yaw = used_yaw;
        StoredObservation event;
        event.type = StoredObservation::Type::Odom;
        event.odom_delta = delta_world;
        event.R = R;
        entry.observations.push_back(event);
        syncCurrentToHistoryBack();
    }
}

void EKFSLAM::update(const MapObs& obs, const Matrix3& R) {
    if (!applyMapUpdate(state_.T_cw, state_.T_mc, state_.P, obs, R)) return;
    retargetOdomReference();

    if (history_enabled_ && !history_.empty()) {
        StoredObservation event;
        event.type = StoredObservation::Type::Map;
        event.map_obs = obs;
        event.R = R;
        history_.back().observations.push_back(event);
        syncCurrentToHistoryBack();
    }
}

EKFDelayedUpdateResult EKFSLAM::applyDelayedEvent(
    const StoredObservation& event, double observation_timestamp) {
    EKFDelayedUpdateResult result;
    if (!history_enabled_ || history_.empty()) {
        result.no_history = true;
        ++delayed_stats_.rejected_no_history;
        return result;
    }

    const double oldest = history_.front().timestamp;
    const double newest = history_.back().timestamp;
    if (observation_timestamp > newest + kHistoryTimeEps) {
        result.future = true;
        ++delayed_stats_.rejected_future;
        return result;
    }
    if (observation_timestamp < oldest - kHistoryTimeEps) {
        result.out_of_range = true;
        ++delayed_stats_.rejected_out_of_range;
        return result;
    }

    int best = 0;
    double best_diff =
        std::abs(history_[0].timestamp - observation_timestamp);
    for (int i = 1; i < (int)history_.size(); ++i) {
        const double diff =
            std::abs(history_[i].timestamp - observation_timestamp);
        const bool tie = std::abs(diff - best_diff) <= kHistoryTimeEps;
        if (diff < best_diff - kHistoryTimeEps ||
            (tie && history_[i].timestamp >= history_[best].timestamp)) {
            best_diff = diff;
            best = i;
        }
    }
    if (best_diff > max_alignment_error_sec_ + kHistoryTimeEps) {
        result.out_of_range = true;
        ++delayed_stats_.rejected_out_of_range;
        return result;
    }
    result.target_index = best;
    result.alignment_error = best_diff;

    HistoryEntry& target = history_[best];
    if (event.type == StoredObservation::Type::Odom &&
        !target.has_prev_char) {
        result.out_of_range = true;
        ++delayed_stats_.rejected_out_of_range;
        return result;
    }

    bool applied = false;
    if (event.type == StoredObservation::Type::Map) {
        applied = applyMapUpdate(target.T_cw, target.T_mc, target.P,
                                 event.map_obs, event.R);
    } else {
        applied = applyOdomUpdate(target.T_cw, target.T_mc, target.P,
                                  event.odom_delta, event.R,
                                  target.prev_char_x, target.prev_char_z,
                                  target.prev_char_yaw);
    }
    if (!applied) {
        result.failed = true;
        return result;
    }
    target.observations.push_back(event);

    int replayed = 0;
    for (int idx = best + 1; idx < (int)history_.size(); ++idx) {
        HistoryEntry& current = history_[idx];
        const HistoryEntry& previous = history_[idx - 1];
        double ref_x = 0.0, ref_z = 0.0, ref_yaw = 0.0;
        characterState(previous.T_cw, previous.T_mc, ref_x, ref_z, ref_yaw);
        current.has_prev_char = true;
        current.prev_char_x = ref_x;
        current.prev_char_z = ref_z;
        current.prev_char_yaw = ref_yaw;
        current.T_cw = previous.T_cw;
        current.T_mc = previous.T_mc;
        current.P = previous.P;
        propagateState(current.T_cw, current.T_mc, current.P,
                       current.delta_from_prev, current.Q_from_prev);

        for (const auto& stored : current.observations) {
            if (stored.type == StoredObservation::Type::Map) {
                applyMapUpdate(current.T_cw, current.T_mc, current.P,
                               stored.map_obs, stored.R);
            } else {
                applyOdomUpdate(current.T_cw, current.T_mc, current.P,
                                stored.odom_delta, stored.R, ref_x, ref_z,
                                ref_yaw);
            }
            characterState(current.T_cw, current.T_mc, ref_x, ref_z, ref_yaw);
        }
        ++replayed;
    }

    const HistoryEntry& latest = history_.back();
    state_.T_cw = latest.T_cw;
    state_.T_mc = latest.T_mc;
    state_.P = latest.P;
    retargetOdomReference();

    result.applied = true;
    result.replayed_steps = replayed;
    ++delayed_stats_.applied;
    delayed_stats_.replayed_steps += (uint64_t)replayed;
    return result;
}

EKFDelayedUpdateResult EKFSLAM::updateDelayed(
    const MapObs& obs, const Matrix3& R, double observation_timestamp) {
    StoredObservation event;
    event.type = StoredObservation::Type::Map;
    event.map_obs = obs;
    event.R = R;
    return applyDelayedEvent(event, observation_timestamp);
}

EKFDelayedUpdateResult EKFSLAM::updateMinimapOdomDelayed(
    const Eigen::Vector3d& delta_world, const Matrix3& R,
    double observation_timestamp) {
    StoredObservation event;
    event.type = StoredObservation::Type::Odom;
    event.odom_delta = delta_world;
    event.R = R;
    return applyDelayedEvent(event, observation_timestamp);
}

} // namespace slam
