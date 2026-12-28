#pragma once

// Every fixed SPHERE-LIVO constant is defined here. Quantities that follow
// from configured parameters are derived where they are used instead:
//   selection shortlist = 3 * total_patch_budget, map insertions = budget / 4
//   update iterations = vio/max_iterations
// The photometric Huber threshold, bias prior and insertion texture threshold
// are fixed intensities. They do not follow vio/img_point_cov, which is tuned
// per sensor (e.g. 100 on Oxford Spires, 1000 on Hilti) and would otherwise
// change them silently.
namespace sphere
{
// Geometric validity of a patch sample.
constexpr double kMinDepth = 0.2;           // m in front of the camera
constexpr double kMinRayPlaneCosine = 0.15; // reject grazing ray-plane intersections
constexpr double kMapVoxelSize = 0.5;       // m, one shared patch per voxel

// Camera brightness prior: frame-to-frame gain changes of about 15 %, and a
// gain that stays within a factor of four of the canonical intensity scale.
constexpr double kGainStd = 0.15;
constexpr double kGainVariance = kGainStd * kGainStd;
constexpr double kMaxGainRatio = 4.0;
constexpr int kBrightnessIterations = 6; // IRLS iterations of the brightness fit
constexpr double kBiasVariance = 100.0;  // intensity^2, frame-to-frame bias prior

// Photometric residuals, in 8-bit intensity units.
constexpr double kPhotometricHuber = 20.0;     // Huber threshold
constexpr double kMinInsertTexture = 100.0;    // squared image gradient at a new patch centre
constexpr int kProbeBorder = 6;                // px, candidate centre to image edge
constexpr int kInsertBorder = 8;               // px, new patch centre to image edge

// Guarded visual update.
constexpr double kMaxStepRotation = 0.03;    // rad per iteration
constexpr double kMaxStepTranslation = 0.08; // m per iteration
constexpr int kMaxBacktracks = 6;            // step halvings before rejecting a step
constexpr int kMinSupportPatches = 5;

// Multi-view appearance (innovations/multi_view_appearance): extra snapshots
// per patch, the minimum angle between stored viewing directions, and the
// agreement a snapshot must show with the reference it was matched against.
constexpr int kAppearanceExtraViews = 3;
constexpr double kAppearanceMinAngleDeg = 15.0;
constexpr double kAppearanceMinZncc = 0.9;
constexpr double kAppearanceMaxMse = 100.0; // intensity^2

// Reference renewal (innovations/renew_reference): a patch is replaced when the
// camera sees it from a clearly different direction, or from much closer.
constexpr double kRenewAngleDeg = 20.0;
constexpr double kRenewDistanceRatio = 0.7;

// LiDAR points probed per camera and frame for map lookup and insertion.
constexpr int kProbeBudget = 2048;
} // namespace sphere
