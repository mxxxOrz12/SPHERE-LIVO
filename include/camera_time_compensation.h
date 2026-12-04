#pragma once

// Per-camera capture-time compensation for unsynchronized multi-camera rigs.
//
// The filter state (R_wb, p_wb) is at the group time t. Camera i captured its
// image at t + dt. Over the short interval dt the body pose is propagated with
// the current angular rate omega_b (body frame, bias corrected) and velocity
// v_w (world frame):
//   R_wb(t+dt) = R_wb * Exp(omega_b * dt),   p_wb(t+dt) = p_wb + v_w * dt.
// The camera point of a world point P is then
//   p_c = Rci * Exp(omega_b dt)^T * R_wb^T * (P - p_wb - v_w dt) + Pci
//       = Rci_eff * R_wb^T * (P - p_wb) + Pci_eff
// with
//   Rci_eff = Rci * Exp(omega_b dt)^T,
//   Pci_eff = Pci - Rci_eff * R_wb^T * v_w * dt.
// Treating this relative motion as constant during one visual update, every
// projection and Jacobian written for a constant IMU-to-camera extrinsic stays
// valid with (Rci_eff, Pci_eff).

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>

namespace sphere
{

inline void compensateCaptureTime(const Eigen::Matrix3d &Rci, const Eigen::Vector3d &Pci,
                                  const Eigen::Matrix3d &R_wb, const Eigen::Vector3d &omega_b,
                                  const Eigen::Vector3d &v_w, double dt,
                                  Eigen::Matrix3d &Rci_eff, Eigen::Vector3d &Pci_eff)
{
  const double angle = omega_b.norm() * std::abs(dt);
  Eigen::Matrix3d delta = Eigen::Matrix3d::Identity();
  if (angle > 1e-12) delta = Eigen::AngleAxisd(omega_b.norm() * dt, omega_b.normalized()).toRotationMatrix();
  Rci_eff = Rci * delta.transpose();
  Pci_eff = Pci - Rci_eff * (R_wb.transpose() * (v_w * dt));
}

} // namespace sphere
