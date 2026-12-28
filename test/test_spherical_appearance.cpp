// Checks for include/spherical_appearance.h (Eigen only).
// Built by catkin when testing is enabled, or directly (one line):
//   g++ -std=c++14 -O2 -I include -I /usr/include/eigen3 test/test_spherical_appearance.cpp
#include "spherical_appearance.h"

#include <cstdio>
#include <cstdlib>

namespace
{
int failures = 0;
void check(bool condition, const char *what)
{
  if (!condition) { ++failures; std::printf("FAIL: %s\n", what); }
}
Eigen::Vector3d around(double angle_deg, double radius = 3.0)
{
  const double a = angle_deg * M_PI / 180.0;
  return Eigen::Vector3d(radius * std::cos(a), radius * std::sin(a), 0.5);
}
SphericalAppearance view(double angle_deg)
{
  SphericalAppearance s;
  s.origin_w = around(angle_deg);
  s.intensity.assign(16, static_cast<float>(angle_deg));
  return s;
}
} // namespace

int main()
{
  const Eigen::Vector3d center(0, 0, 0.5), insertion = around(0);
  const double min_angle = 15.0 * M_PI / 180.0;
  std::vector<SphericalAppearance> extras;

  // Selection: no extras -> insertion appearance; otherwise the closest direction.
  check(sphere::selectAppearanceView(center, insertion, extras, around(80)) == -1, "no extras uses insertion view");
  extras = {view(60), view(120)};
  check(sphere::selectAppearanceView(center, insertion, extras, around(5)) == -1, "near insertion direction");
  check(sphere::selectAppearanceView(center, insertion, extras, around(70)) == 0, "closest extra (60 deg)");
  check(sphere::selectAppearanceView(center, insertion, extras, around(110)) == 1, "closest extra (120 deg)");
  check(sphere::selectAppearanceView(center, insertion, extras, around(70, 9.0)) == 0, "distance does not matter");

  // Writing: skip near any stored direction, append while room, then replace the closest extra.
  check(sphere::appearanceSlotToWrite(center, insertion, extras, around(10), 3, min_angle) == -2, "skip near insertion");
  check(sphere::appearanceSlotToWrite(center, insertion, extras, around(66), 3, min_angle) == -2, "skip near extra");
  check(sphere::appearanceSlotToWrite(center, insertion, extras, around(180), 3, min_angle) == -1, "append with room");
  extras.push_back(view(180));
  check(sphere::appearanceSlotToWrite(center, insertion, extras, around(160), 3, min_angle) == 2,
        "full: replace closest extra (180 deg)");
  check(sphere::appearanceSlotToWrite(center, insertion, extras, around(-90), 3, min_angle) == 2,
        "full: replace closest extra (-90 is nearest to 180 among extras)");

  // Acceptance: ZNCC and canonical MSE against the matched reference.
  std::vector<float> reference(16), candidate(16);
  for (int j = 0; j < 16; ++j) reference[j] = candidate[j] = 50.0f + 10.0f * (j % 4) + 3.0f * (j / 4);
  check(sphere::appearanceSnapshotAcceptable(candidate, reference, 0.9, 100.0), "identical snapshot accepted");
  for (auto &v : candidate) v += 5.0f;
  check(sphere::appearanceSnapshotAcceptable(candidate, reference, 0.9, 100.0), "small offset accepted (MSE 25)");
  for (auto &v : candidate) v += 10.0f;
  check(!sphere::appearanceSnapshotAcceptable(candidate, reference, 0.9, 100.0), "large offset rejected (MSE 225)");
  for (int j = 0; j < 16; ++j) candidate[j] = reference[15 - j];
  check(!sphere::appearanceSnapshotAcceptable(candidate, reference, 0.9, 1e9), "reversed pattern rejected by ZNCC");
  check(!sphere::appearanceSnapshotAcceptable(std::vector<float>(15, 1.f), reference, 0.0, 1e9), "size mismatch rejected");

  // Reference renewal: direction change above 20 degrees, or much closer.
  const double max_angle = 20.0 * M_PI / 180.0;
  check(!sphere::referenceOutdated(center, insertion, insertion, max_angle, 0.7), "same view is kept");
  check(!sphere::referenceOutdated(center, insertion, around(15), max_angle, 0.7), "15 deg is kept");
  check(sphere::referenceOutdated(center, insertion, around(25), max_angle, 0.7), "25 deg is outdated");
  check(!sphere::referenceOutdated(center, insertion, center + 0.8 * (insertion - center), max_angle, 0.7), "0.8 distance is kept");
  check(sphere::referenceOutdated(center, insertion, center + 0.6 * (insertion - center), max_angle, 0.7), "0.6 distance is outdated");
  check(!sphere::referenceOutdated(center, insertion, center + 2.0 * (insertion - center), max_angle, 0.7), "farther is kept");

  if (failures) { std::printf("%d check(s) failed\n", failures); return EXIT_FAILURE; }
  std::printf("all spherical appearance checks passed\n");
  return EXIT_SUCCESS;
}
