#include "slam/ekf_slam.h"
#include "slam/types.h"
#include <Eigen/Eigenvalues>
#include <cmath>
#include <iostream>
#include <string>

using namespace slam;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

SE3 poseAt(double x, double z, double yaw) {
    Eigen::AngleAxisd aa(yaw, Eigen::Vector3d::UnitY());
    return makeT(aa.toRotationMatrix(), Eigen::Vector3d(x, 0.0, z));
}

MapObs mapObsAt(const SE3& T_mw) {
    const Eigen::Vector3d t = T_mw.translation();
    const Eigen::Matrix3d R = T_mw.rotationMatrix();
    MapObs obs;
    obs << t(0), t(2), std::atan2(R(0, 2), R(2, 2));
    return obs;
}

Eigen::Vector3d worldCharDelta(const SE3& T_a, const SE3& T_b) {
    const Eigen::Vector3d ta = T_a.translation();
    const Eigen::Vector3d tb = T_b.translation();
    const Eigen::Matrix3d Ra = T_a.rotationMatrix();
    const Eigen::Matrix3d Rb = T_b.rotationMatrix();
    Eigen::Vector3d d;
    d << tb(0) - ta(0), tb(2) - ta(2),
        std::atan2(std::sin(std::atan2(Rb(0, 2), Rb(2, 2)) -
                            std::atan2(Ra(0, 2), Ra(2, 2))),
                   std::cos(std::atan2(Rb(0, 2), Rb(2, 2)) -
                            std::atan2(Ra(0, 2), Ra(2, 2))));
    return d;
}

Matrix12 initialCovariance() {
    Matrix12 P = Matrix12::Zero();
    for (int i = 0; i < 3; ++i) P(i, i) = 0.25;
    for (int i = 3; i < 6; ++i) P(i, i) = 0.01;
    for (int i = 6; i < 12; ++i) P(i, i) = 1e-4;
    return P;
}

Matrix12 processCovariance() {
    Matrix12 Q = Matrix12::Zero();
    for (int i = 0; i < 3; ++i) Q(i, i) = 1e-3;
    for (int i = 3; i < 6; ++i) Q(i, i) = 1e-4;
    return Q;
}

void testDelayedAbsoluteObservation() {
    std::cout << "\nDelayed absolute observation\n";
    const SE3 T_mc = makeT(Matrix3::Identity(), Eigen::Vector3d(0.2, 0.0, 0.3));
    const SE3 T_mc_guess = T_mc;
    const SE3 T_mw_0 = poseAt(0.0, 0.0, 0.0);
    const SE3 T_cw_0 = T_mw_0 * T_mc.inverse();
    const Matrix12 P0 = initialCovariance();
    const Matrix12 Q = processCovariance();

    Matrix3 R = Matrix3::Zero();
    R.diagonal() << 0.04, 0.04, 0.01;

    EKFSLAM immediate;
    EKFSLAM delayed;
    immediate.init(T_cw_0, T_mc_guess, P0, 0.0);
    delayed.init(T_cw_0, T_mc_guess, P0, 0.0);

    const int steps = 30;
    SE3 prev_cw = T_cw_0;
    MapObs obs15 = MapObs::Zero();
    MapObs obs20 = MapObs::Zero();
    bool all_predict_ok = true;
    for (int k = 1; k <= steps; ++k) {
        const double t = 0.1 * k;
        const SE3 T_mw = poseAt(0.25 * t, 0.10 * t, 0.03 * t);
        const SE3 T_cw = T_mw * T_mc.inverse();
        const SE3 delta = prev_cw.inverse() * T_cw;
        prev_cw = T_cw;

        const bool pred_i = immediate.predict(delta, Q, t);
        const bool pred_d = delayed.predict(delta, Q, t);
        all_predict_ok = all_predict_ok && pred_i && pred_d;

        const MapObs true_obs = mapObsAt(T_mw);
        if (k == 15) {
            obs15 = true_obs;
            obs15(0) += 0.5;
            obs15(1) -= 0.3;
            obs15(2) += 0.08;
            immediate.update(obs15, R);
        } else if (k == 20) {
            obs20 = true_obs;
            obs20(0) -= 0.2;
            obs20(1) += 0.1;
            obs20(2) -= 0.03;
            immediate.update(obs20, R);
            delayed.update(obs20, R);
        }
    }
    check(all_predict_ok, "timestamped prediction advances history");

    const auto result = delayed.updateDelayed(obs15, R, 1.5);
    check(result.applied && !result.out_of_range && !result.future,
          "delayed update applied");
    check(result.target_index == 15 && result.replayed_steps == 15,
          "target history index and replay count",
          "index=" + std::to_string(result.target_index) +
              " replayed=" + std::to_string(result.replayed_steps));
    check(result.alignment_error < 1e-9, "observation timestamp aligned",
          "error=" + std::to_string(result.alignment_error));

    const SE3 pose_diff =
        immediate.getCameraPose().inverse() * delayed.getCameraPose();
    const SE3 ext_diff =
        immediate.getExtrinsic().inverse() * delayed.getExtrinsic();
    const double pose_err = pose_diff.log().norm();
    const double ext_err = ext_diff.log().norm();
    const double cov_err =
        (immediate.getCovariance() - delayed.getCovariance())
            .cwiseAbs()
            .maxCoeff();
    check(pose_err < 1e-8, "delayed replay matches immediate camera pose",
          "log_err=" + std::to_string(pose_err));
    check(ext_err < 1e-8, "delayed replay matches immediate extrinsic",
          "log_err=" + std::to_string(ext_err));
    check(cov_err < 1e-8, "delayed replay matches immediate covariance",
          "max_diff=" + std::to_string(cov_err));
    check(delayed.delayedStats().applied == 1 &&
              delayed.delayedStats().replayed_steps == 15,
          "delayed statistics updated");

    const Matrix12 P = delayed.getCovariance();
    const double asym = (P - P.transpose()).cwiseAbs().maxCoeff();
    Eigen::SelfAdjointEigenSolver<Matrix12> eig(0.5 * (P + P.transpose()));
    check(asym < 1e-9 && eig.eigenvalues().minCoeff() >= -1e-8,
          "delayed covariance remains symmetric PSD",
          "min_eig=" + std::to_string(eig.eigenvalues().minCoeff()));
}

void testDelayedOdometry() {
    std::cout << "\nDelayed minimap odometry\n";
    const SE3 T_mc = makeT(Matrix3::Identity(), Eigen::Vector3d(0.1, 0.0, 0.2));
    const SE3 T_mw_0 = poseAt(0.0, 0.0, 0.0);
    const SE3 T_cw_0 = T_mw_0 * T_mc.inverse();
    const Matrix12 P0 = initialCovariance();
    const Matrix12 Q = processCovariance();
    Matrix3 R = Matrix3::Zero();
    R.diagonal() << 0.02, 0.02, 0.01;

    SE3 T_mw[5];
    SE3 T_cw[5];
    for (int i = 0; i < 5; ++i) {
        const double t = 0.1 * i;
        T_mw[i] = poseAt(0.3 * t, 0.15 * t, 0.05 * t);
        T_cw[i] = T_mw[i] * T_mc.inverse();
    }

    EKFSLAM immediate;
    EKFSLAM delayed;
    immediate.init(T_cw[0], T_mc, P0, 0.0);
    delayed.init(T_cw[0], T_mc, P0, 0.0);

    Eigen::Vector3d biased_odom = Eigen::Vector3d::Zero();
    for (int k = 1; k <= 4; ++k) {
        const SE3 delta = T_cw[k - 1].inverse() * T_cw[k];
        const double t = 0.1 * k;
        immediate.predict(delta, Q, t);
        delayed.predict(delta, Q, t);

        if (k == 1) {
            const Eigen::Vector3d true_odom =
                worldCharDelta(T_mw[0], T_mw[1]);
            immediate.updateMinimapOdom(true_odom, R);
            delayed.updateMinimapOdom(true_odom, R);
        } else if (k == 2) {
            biased_odom = worldCharDelta(T_mw[1], T_mw[2]);
            biased_odom << biased_odom(0) + 0.2, biased_odom(1) + 0.1,
                biased_odom(2) + 0.03;
            immediate.updateMinimapOdom(biased_odom, R);
        }
    }

    const auto result =
        delayed.updateMinimapOdomDelayed(biased_odom, R, 0.2);
    check(result.applied && result.out_of_range == false,
          "delayed odometry applied");
    check(result.target_index == 2 && result.replayed_steps == 2,
          "delayed odometry target and replay",
          "index=" + std::to_string(result.target_index) +
              " replayed=" + std::to_string(result.replayed_steps));

    const SE3 pose_diff =
        immediate.getCameraPose().inverse() * delayed.getCameraPose();
    const double pose_err = pose_diff.log().norm();
    const double cov_err =
        (immediate.getCovariance() - delayed.getCovariance())
            .cwiseAbs()
            .maxCoeff();
    check(pose_err < 1e-8, "delayed odometry replay matches immediate",
          "log_err=" + std::to_string(pose_err));
    check(cov_err < 1e-8, "delayed odometry covariance matches immediate",
          "max_diff=" + std::to_string(cov_err));
}

void testHistoryBoundsAndRejection() {
    std::cout << "\nHistory bounds and rejection\n";
    const SE3 T_mc = SE3();
    const SE3 T_cw_0 = SE3();
    const Matrix12 P0 = initialCovariance();
    const Matrix12 Q = processCovariance();

    EKFSLAM ekf;
    ekf.setHistoryLimits(4, 0.0, 0.2);
    ekf.init(T_cw_0, T_mc, P0, 0.0);
    for (int k = 1; k <= 8; ++k) {
        const SE3 delta =
            poseAt(0.05 * k, 0.0, 0.0).inverse() *
            poseAt(0.05 * (k + 1), 0.0, 0.0);
        ekf.predict(delta, Q, 0.1 * k);
    }
    check(ekf.historySize() == 4, "history respects max entry limit",
          "size=" + std::to_string(ekf.historySize()));
    check(ekf.historyStartTime() > 0.45 &&
              std::abs(ekf.historyEndTime() - 0.8) < 1e-9,
          "history prunes oldest states",
          "range=[" + std::to_string(ekf.historyStartTime()) + "," +
              std::to_string(ekf.historyEndTime()) + "]");
    check(ekf.delayedStats().pruned_entries == 5,
          "pruned entry counter",
          "pruned=" + std::to_string(ekf.delayedStats().pruned_entries));

    const SE3 before = ekf.getCameraPose();
    const Matrix12 before_P = ekf.getCovariance();
    MapObs obs;
    obs << 1.0, 2.0, 0.1;
    Matrix3 R = Matrix3::Identity() * 0.01;

    const auto old_result = ekf.updateDelayed(obs, R, 0.05);
    check(old_result.out_of_range && !old_result.applied,
          "reject observation older than history");
    const auto future_result = ekf.updateDelayed(obs, R, 2.0);
    check(future_result.future && !future_result.applied,
          "reject future observation timestamp");
    check((ekf.getCameraPose().translation() - before.translation()).norm() <
                  1e-12 &&
              (ekf.getCovariance() - before_P).cwiseAbs().maxCoeff() < 1e-12,
          "rejected updates leave state unchanged");
    check(ekf.delayedStats().rejected_out_of_range == 1 &&
              ekf.delayedStats().rejected_future == 1,
          "rejection counters updated");

    const auto aligned = ekf.updateDelayed(obs, R, 0.75);
    check(aligned.applied && aligned.target_index == 3,
          "snap delayed timestamp to nearest state",
          "alignment=" + std::to_string(aligned.alignment_error));

    EKFSLAM legacy;
    legacy.init(T_cw_0, T_mc, P0);
    const auto no_history = legacy.updateDelayed(obs, R, 0.0);
    check(no_history.no_history && !no_history.applied,
          "legacy EKF rejects delayed update without history");
    legacy.predict(SE3(), Q);
    legacy.update(obs, R);
    check(legacy.historySize() == 0,
          "legacy API does not allocate history");
}

} // namespace

int main() {
    testDelayedAbsoluteObservation();
    testDelayedOdometry();
    testHistoryBoundsAndRejection();
    std::cout << "\n";
    if (g_failures == 0) {
        std::cout << "All delayed EKF checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " delayed EKF check(s) FAILED.\n";
    return 1;
}
