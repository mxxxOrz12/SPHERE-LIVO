// Checks for include/spherical_information_selector.h (Eigen only).
// Built by catkin when testing is enabled, or directly (one line):
//   g++ -std=c++14 -O2 -I include -I /usr/include/eigen3 test/test_information_selector.cpp
#include "spherical_information_selector.h"

#include <cstdio>
#include <cstdlib>
#include <random>
#include <set>

int main()
{
  std::mt19937 rng(7);
  std::normal_distribution<double> normal(0, 1);
  int failures = 0;
  for (int trial = 0; trial < 200; ++trial)
  {
    const int count = 30 + static_cast<int>(rng() % 120);
    std::vector<SphericalInformationCandidate> candidates(count);
    for (int i = 0; i < count; ++i)
    {
      Eigen::Matrix<double, 8, 3> factor;
      for (int r = 0; r < 8; ++r)
        for (int k = 0; k < 3; ++k) factor(r, k) = normal(rng) * (i % 3 == 0 ? 3 : 1);
      const Eigen::Matrix<double, 8, 8> joint = 0.1 * factor * factor.transpose();
      candidates[i].whitened = joint.topLeftCorner<6, 6>();
      candidates[i].brightness_coupling = joint.topRightCorner<6, 2>();
      candidates[i].brightness_information = joint.bottomRightCorner<2, 2>();
      candidates[i].camera = (i * 7 + trial) % 3;
      candidates[i].world_patch = rng() % (count * 2) + 1;
    }
    const size_t budget = 10 + rng() % 60, camera_limit = 1 + rng() % 3;
    const auto selected = selectSphericalInformation(candidates, budget, camera_limit);
    std::set<size_t> indices(selected.begin(), selected.end()), patches, cameras;
    for (size_t i : selected) { patches.insert(candidates[i].world_patch); cameras.insert(candidates[i].camera); }
    if (selected.size() > budget || indices.size() != selected.size() || patches.size() != selected.size() ||
        cameras.size() > camera_limit)
    { ++failures; std::printf("FAIL: budget, one observation per patch or camera limit violated\n"); }
    if (selected != selectSphericalInformation(candidates, budget, camera_limit))
    { ++failures; std::printf("FAIL: selection is not deterministic\n"); }
  }
  if (failures) { std::printf("%d check(s) failed\n", failures); return EXIT_FAILURE; }
  std::printf("all information selector checks passed\n");
  return EXIT_SUCCESS;
}
