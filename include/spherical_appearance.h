#pragma once

// Multi-view reference appearance for a world-anchored spherical patch.
//
// A patch's 3D samples are fixed at insertion; only its appearance (the
// canonical-brightness intensity of each sample) depends on the viewpoint.
// Besides the appearance recorded at insertion, a patch can keep a few extra
// snapshots taken from clearly different viewing directions after verified
// (committed) visual updates. Each observation uses the snapshot whose
// viewing direction is closest to the current camera's.

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

struct SphericalAppearance
{
  Eigen::Vector3d origin_w = Eigen::Vector3d::Zero(); // camera centre of the snapshot
  std::vector<float> intensity;                       // canonical brightness per sample
};

namespace sphere
{

// Cosine between the directions from two camera centres to a patch centre.
inline double viewCosine(const Eigen::Vector3d &center, const Eigen::Vector3d &origin_a,
                         const Eigen::Vector3d &origin_b)
{
  const Eigen::Vector3d a = center - origin_a, b = center - origin_b;
  const double norm = a.norm() * b.norm();
  return norm > 1e-12 ? a.dot(b) / norm : 1.0;
}

// Snapshot to use from camera_origin: -1 is the insertion appearance (taken
// from insertion_origin), i >= 0 is extras[i]. Ties keep the lower index.
inline int selectAppearanceView(const Eigen::Vector3d &center, const Eigen::Vector3d &insertion_origin,
                                const std::vector<SphericalAppearance> &extras,
                                const Eigen::Vector3d &camera_origin)
{
  int best = -1;
  double best_cos = viewCosine(center, insertion_origin, camera_origin);
  for (size_t i = 0; i < extras.size(); ++i)
  {
    const double c = viewCosine(center, extras[i].origin_w, camera_origin);
    if (c > best_cos) { best_cos = c; best = static_cast<int>(i); }
  }
  return best;
}

// True when a patch created from reference_origin should be replaced by one seen
// from new_origin: the viewing direction changed by more than max_angle_rad, so
// an error of the patch depth shifts it sideways, or the camera is now closer
// than distance_ratio times the original distance and sees finer texture.
inline bool referenceOutdated(const Eigen::Vector3d &center, const Eigen::Vector3d &reference_origin,
                              const Eigen::Vector3d &new_origin, double max_angle_rad, double distance_ratio)
{
  return viewCosine(center, reference_origin, new_origin) < std::cos(max_angle_rad) ||
         (center - new_origin).norm() < distance_ratio * (center - reference_origin).norm();
}

// Where a snapshot taken from new_origin should go. Returns -2 when an
// existing appearance (insertion or extra) already lies within min_angle of
// this viewing direction, -1 to append while fewer than max_extras exist,
// otherwise the index of the extra snapshot closest in direction (replaced,
// so the stored directions stay spread out).
inline int appearanceSlotToWrite(const Eigen::Vector3d &center, const Eigen::Vector3d &insertion_origin,
                                 const std::vector<SphericalAppearance> &extras,
                                 const Eigen::Vector3d &new_origin, size_t max_extras, double min_angle_rad)
{
  const double min_cos = std::cos(min_angle_rad);
  if (viewCosine(center, insertion_origin, new_origin) >= min_cos) return -2;
  int closest = -1;
  double closest_cos = -2.0;
  for (size_t i = 0; i < extras.size(); ++i)
  {
    const double c = viewCosine(center, extras[i].origin_w, new_origin);
    if (c >= min_cos) return -2;
    if (c > closest_cos) { closest_cos = c; closest = static_cast<int>(i); }
  }
  if (extras.size() < max_extras) return -1;
  return closest;
}

// A new snapshot must agree with the reference it was matched against:
// ZNCC at least min_zncc and mean squared canonical-intensity difference at
// most max_mse. Both vectors are in canonical brightness units.
inline bool appearanceSnapshotAcceptable(const std::vector<float> &candidate, const std::vector<float> &reference,
                                         double min_zncc, double max_mse)
{
  const size_t count = candidate.size();
  if (!count || count != reference.size()) return false;
  double sc = 0, sr = 0, scc = 0, srr = 0, scr = 0, squared_error = 0;
  for (size_t j = 0; j < count; ++j)
  {
    const double c = candidate[j], r = reference[j];
    if (!std::isfinite(c) || !std::isfinite(r)) return false;
    sc += c; sr += r; scc += c * c; srr += r * r; scr += c * r;
    squared_error += (c - r) * (c - r);
  }
  const double covariance = scr - sc * sr / count;
  const double candidate_variance = std::max(0.0, scc - sc * sc / count);
  const double reference_variance = std::max(0.0, srr - sr * sr / count);
  const double zncc = covariance / std::sqrt(std::max(candidate_variance * reference_variance, 1e-12));
  return std::isfinite(zncc) && zncc >= min_zncc && squared_error / count <= max_mse;
}

} // namespace sphere
