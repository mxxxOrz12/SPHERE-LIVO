// Checks for include/camera_time_compensation.h (Eigen only).
// Built by catkin when testing is enabled, or directly (one line):
//   g++ -std=c++14 -O2 -I include -I /usr/include/eigen3 test/test_camera_time_compensation.cpp
#include "camera_time_compensation.h"

#include <cstdio>
#include <cstdlib>
#include <random>

int main()
{
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0, 1);
  auto rotation = [&](double scale)
  {
    const Eigen::Vector3d axis(n(rng), n(rng), n(rng));
    return Eigen::AngleAxisd(scale * axis.norm(), axis.normalized()).toRotationMatrix();
  };
  double worst = 0.0, worst_zero = 0.0;
  for (int trial = 0; trial < 1000; ++trial)
  {
    const Eigen::Matrix3d Rci = rotation(2.0), R_wb = rotation(3.0);
    const Eigen::Vector3d Pci(n(rng) * 0.1, n(rng) * 0.1, n(rng) * 0.1), p_wb(n(rng), n(rng), n(rng));
    const Eigen::Vector3d omega_b(n(rng), n(rng), n(rng)), v_w(n(rng), n(rng), n(rng));
    const double dt = 0.04 * n(rng);
    const Eigen::Vector3d P(n(rng) * 5, n(rng) * 5, n(rng) * 5);

    // Ground truth: propagate the body pose to t + dt, then project.
    const Eigen::Matrix3d delta = Eigen::AngleAxisd(omega_b.norm() * dt, omega_b.normalized()).toRotationMatrix();
    const Eigen::Matrix3d R_true = R_wb * delta;
    const Eigen::Vector3d p_true = p_wb + v_w * dt;
    const Eigen::Vector3d expected = Rci * R_true.transpose() * (P - p_true) + Pci;

    Eigen::Matrix3d Rci_eff;
    Eigen::Vector3d Pci_eff;
    sphere::compensateCaptureTime(Rci, Pci, R_wb, omega_b, v_w, dt, Rci_eff, Pci_eff);
    const Eigen::Vector3d got = Rci_eff * R_wb.transpose() * (P - p_wb) + Pci_eff;
    worst = std::max(worst, (got - expected).norm());

    sphere::compensateCaptureTime(Rci, Pci, R_wb, omega_b, v_w, 0.0, Rci_eff, Pci_eff);
    worst_zero = std::max(worst_zero, (Rci_eff - Rci).norm() + (Pci_eff - Pci).norm());
  }
  const bool ok = worst < 1e-12 && worst_zero == 0.0;
  std::printf("%s (max projection error %.1e, zero-offset change %.1e)\n",
              ok ? "all camera time compensation checks passed" : "FAIL", worst, worst_zero);
  return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
