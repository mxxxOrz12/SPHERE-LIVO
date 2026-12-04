// Checks for include/schmidt_pose_update.h (Eigen only).
// Built by catkin when testing is enabled, or directly (one line):
//   g++ -std=c++14 -O2 -I include -I /usr/include/eigen3 test/test_schmidt_pose_update.cpp
#include "schmidt_pose_update.h"

#include <Eigen/Dense>
#include <cstdio>
#include <cstdlib>
#include <random>

int main()
{
  constexpr int N = 19, M = 40;
  using MatN = Eigen::Matrix<double, N, N>;
  std::mt19937 rng(11);
  std::normal_distribution<double> n(0, 1);
  double worst_cov = 0, worst_mean = 0, worst_sym = 0, worst_unchanged = 0;
  for (int trial = 0; trial < 200; ++trial)
  {
    Eigen::Matrix<double, N, N> L;
    for (int r = 0; r < N; ++r)
      for (int c = 0; c < N; ++c) L(r, c) = n(rng) * (r == c ? 2.0 : 0.3);
    const MatN P = L * L.transpose() * 0.01 + MatN::Identity() * 1e-4;
    Eigen::Matrix<double, M, 6> H;
    for (int r = 0; r < M; ++r)
      for (int c = 0; c < 6; ++c) H(r, c) = n(rng);
    const double sigma2 = 0.5;
    const Eigen::Matrix<double, M, M> R = sigma2 * Eigen::Matrix<double, M, M>::Identity();
    const Eigen::Matrix<double, 6, 6> V = H.transpose() * H / sigma2;
    Eigen::Matrix<double, M, 1> residual;
    for (int r = 0; r < M; ++r) residual(r) = n(rng);

    // Reference: Kalman gain for the pose only, zero gain for other states,
    // Joseph-form covariance.
    Eigen::Matrix<double, M, N> Hfull = Eigen::Matrix<double, M, N>::Zero();
    Hfull.leftCols<6>() = H;
    const Eigen::Matrix<double, 6, 6> Ppp = P.topLeftCorner<6, 6>();
    const Eigen::Matrix<double, 6, M> Kp = Ppp * H.transpose() * (H * Ppp * H.transpose() + R).inverse();
    Eigen::Matrix<double, N, M> K = Eigen::Matrix<double, N, M>::Zero();
    K.topRows<6>() = Kp;
    const MatN IKH = MatN::Identity() - K * Hfull;
    const MatN reference = IKH * P * IKH.transpose() + K * R * K.transpose();

    MatN posterior;
    if (!sphere::schmidtPoseCovariance<N>(P, V, posterior)) { std::printf("FAIL: update failed\n"); return EXIT_FAILURE; }
    worst_cov = std::max(worst_cov, (posterior - reference).norm() / reference.norm());
    worst_sym = std::max(worst_sym, (posterior - posterior.transpose()).norm());
    worst_unchanged = std::max(worst_unchanged, (posterior.bottomRightCorner<N - 6, N - 6>() -
                                                 P.bottomRightCorner<N - 6, N - 6>()).norm());

    // Mean: one Gauss-Newton step from the prior equals the Kalman pose update.
    Eigen::Matrix<double, 6, 6> Ipp;
    sphere::marginalPoseInformation<N>(P, Ipp);
    const Eigen::Matrix<double, 6, 1> g = -H.transpose() * residual / sigma2; // gradient of 0.5|r - H d|^2/sigma2 at d=0
    const Eigen::Matrix<double, 6, 1> step = -(Ipp + V).ldlt().solve(g);
    const Eigen::Matrix<double, 6, 1> kalman = Kp * residual;
    worst_mean = std::max(worst_mean, (step - kalman).norm() / std::max(1e-12, kalman.norm()));
  }
  const bool ok = worst_cov < 1e-9 && worst_mean < 1e-9 && worst_sym < 1e-12 && worst_unchanged == 0.0;
  std::printf("%s (covariance rel. error %.1e, pose step rel. error %.1e, asymmetry %.1e, other block change %.1e)\n",
              ok ? "all Schmidt pose update checks passed" : "FAIL", worst_cov, worst_mean, worst_sym, worst_unchanged);
  return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
