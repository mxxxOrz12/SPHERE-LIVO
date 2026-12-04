#pragma once

// Pose-only (Schmidt) visual update.
//
// The visual residual constrains only the 6-DoF pose block (rotation, position:
// the first six error-state components). A standard Kalman update still moves
// every other state (velocity, IMU biases, gravity, ...) through their prior
// correlation with the pose. A Schmidt ("consider") update keeps those states
// and their covariance unchanged and updates only the pose and its
// cross-covariances, with the gain that is optimal for the pose:
//   K_p = P_pp H' (H P_pp H' + R)^-1,  K_x = 0.
// In information form with I_pp = P_pp^-1 (the marginal pose information) and
// V = H' R^-1 H (the 6x6 visual information):
//   A      = I_pp + V
//   P_pp+  = A^-1
//   P_px+  = A^-1 I_pp P_px            ( = (I - K_p H) P_px )
//   P_xx+  = P_xx
// and the Gauss-Newton pose step is  -A^-1 (I_pp * (pose - prior_pose) + g).

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace sphere
{

// Marginal information of the pose block of covariance P. Returns false if
// the pose block is not positive definite.
template <int N>
bool marginalPoseInformation(const Eigen::Matrix<double, N, N> &P, Eigen::Matrix<double, 6, 6> &information)
{
  const Eigen::Matrix<double, 6, 6> pose = 0.5 * (P.template topLeftCorner<6, 6>() +
                                                  P.template topLeftCorner<6, 6>().transpose());
  Eigen::LLT<Eigen::Matrix<double, 6, 6>> factor(pose);
  if (factor.info() != Eigen::Success) return false;
  information = factor.solve(Eigen::Matrix<double, 6, 6>::Identity());
  information = 0.5 * (information + information.transpose()).eval();
  return information.allFinite();
}

// Posterior covariance of the Schmidt update. visual_information is the 6x6
// pose information of the visual measurements (already divided by the
// photometric variance). Returns false on a numerical failure.
template <int N>
bool schmidtPoseCovariance(const Eigen::Matrix<double, N, N> &P, const Eigen::Matrix<double, 6, 6> &visual_information,
                           Eigen::Matrix<double, N, N> &posterior)
{
  static_assert(N > 6, "state must contain more than the pose");
  Eigen::Matrix<double, 6, 6> prior_information;
  if (!marginalPoseInformation<N>(P, prior_information)) return false;
  const Eigen::Matrix<double, 6, 6> A =
      prior_information + 0.5 * (visual_information + visual_information.transpose());
  Eigen::LLT<Eigen::Matrix<double, 6, 6>> factor(A);
  if (factor.info() != Eigen::Success) return false;
  const Eigen::Matrix<double, 6, 6> pose_covariance = factor.solve(Eigen::Matrix<double, 6, 6>::Identity());
  const Eigen::Matrix<double, 6, 6> transfer = pose_covariance * prior_information; // A^-1 I_pp
  posterior = P;
  posterior.template topLeftCorner<6, 6>() = 0.5 * (pose_covariance + pose_covariance.transpose());
  const Eigen::Matrix<double, 6, N - 6> cross = transfer * P.template topRightCorner<6, N - 6>();
  posterior.template topRightCorner<6, N - 6>() = cross;
  posterior.template bottomLeftCorner<N - 6, 6>() = cross.transpose();
  return posterior.allFinite();
}

} // namespace sphere
