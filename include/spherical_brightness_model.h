#pragma once

#include "sphere_constants.h"
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

struct SphericalBrightnessFit
{
  double gain = 1, bias = 0, mean = 0;
  double exposure_gain = 1; // unbiased scale for storing references, see below
  Eigen::Matrix2d centered_prior = Eigen::Matrix2d::Zero();
  Eigen::Vector2d centered_prior_gradient = Eigen::Vector2d::Zero();
  bool valid = false;
  bool gain_constrained = false;
};

// Camera-wide affine brightness, current = gain*raw + bias, fitted against
// references in canonical intensity units. The temporal prior on gain uses
// sphere::kGainVariance and on bias sphere::kBiasVariance. It is counted once
// per camera and frame.
inline SphericalBrightnessFit fitSphericalBrightness(
    const std::vector<std::pair<double, double>> &samples, const std::vector<double> &sample_weights,
    double prior_gain, double prior_bias, double image_variance, double huber_threshold)
{
  SphericalBrightnessFit result;
  result.gain = prior_gain; result.bias = prior_bias;
  if (samples.empty() || sample_weights.size() != samples.size() ||
      !std::isfinite(prior_gain) || !std::isfinite(prior_bias) ||
      !std::isfinite(image_variance) || image_variance <= 0 ||
      !std::isfinite(huber_threshold) || huber_threshold <= 0) return result;
  if (std::any_of(sample_weights.begin(),sample_weights.end(),[](double w){return !std::isfinite(w) || w<0;}))
    return result;
  double mean = 0;
  for (const auto &sample : samples)
  {
    if (!std::isfinite(sample.first) || !std::isfinite(sample.second)) return result;
    mean += sample.first;
  }
  result.mean = mean/samples.size();
  Eigen::Matrix2d from_centered;
  from_centered << 1,0,-result.mean,1;
  Eigen::Matrix2d raw_prior = Eigen::Matrix2d::Zero();
  raw_prior(0,0) = image_variance/sphere::kGainVariance;
  raw_prior(1,1) = image_variance/sphere::kBiasVariance;
  result.centered_prior = from_centered.transpose()*raw_prior*from_centered;
  const Eigen::Vector2d prior(prior_gain, prior_bias);
  const Eigen::Vector2d prior_rhs = from_centered.transpose()*raw_prior*prior;
  const double min_gain = 1.0/sphere::kMaxGainRatio, max_gain = sphere::kMaxGainRatio;
  for (int iteration = 0; iteration < sphere::kBrightnessIterations; ++iteration)
  {
    Eigen::Matrix2d information = result.centered_prior;
    Eigen::Vector2d rhs = prior_rhs;
    for (size_t i = 0; i < samples.size(); ++i)
    {
      const auto &sample = samples[i];
      const double residual = result.gain*sample.first+result.bias-sample.second;
      const double weight = sample_weights[i] *
                            std::min(1.0,huber_threshold/std::max(std::abs(residual),1e-9));
      const Eigen::Vector2d design(sample.first-result.mean,1);
      information.noalias() += weight*design*design.transpose();
      rhs.noalias() += weight*design*sample.second;
    }
    Eigen::LDLT<Eigen::Matrix2d> factor(information);
    if (factor.info() != Eigen::Success || !factor.isPositive()) return result;
    Eigen::Vector2d centered = factor.solve(rhs);
    if (!centered.allFinite()) return result;
    result.gain_constrained = centered(0) < min_gain || centered(0) > max_gain;
    if (result.gain_constrained)
    {
      // Exact box-constrained solution of this IRLS quadratic: hold gain
      // at the active bound and re-solve bias, rather than clamp both or
      // discard the whole camera. Centered parameter #1 is b+mean*g.
      centered(0) = std::max(min_gain,std::min(max_gain,centered(0)));
      centered(1) = (rhs(1)-information(1,0)*centered(0))/information(1,1);
    }
    const Eigen::Vector2d raw = from_centered*centered;
    if (!raw.allFinite()) return result;
    result.gain = raw(0); result.bias = raw(1);
  }
  {
    // Exposure ratio between the map and this image. The least-squares gain above
    // is right for the pose residuals of this frame, but it is biased low: noise
    // and misalignment of the image act as errors in the regressor. Patches stored
    // with that gain are the reference of later frames, so the bias compounds.
    // Both sides are equally noisy here; without an offset and with the scale taken
    // from the ratio of second moments, the noise cancels.
    // The robust weights use the residual of this model for the same reason.
    double scale = prior_gain;
    for (int iteration = 0; iteration < sphere::kBrightnessIterations; ++iteration)
    {
      double image = 0, reference = 0;
      for (size_t i = 0; i < samples.size(); ++i)
      {
        const double residual = scale*samples[i].first-samples[i].second;
        const double weight = sample_weights[i]*std::min(1.0,huber_threshold/std::max(std::abs(residual),1e-9));
        image += weight*samples[i].first*samples[i].first;
        reference += weight*samples[i].second*samples[i].second;
      }
      if (!(image > 1e-9)) break;
      scale = std::max(min_gain,std::min(max_gain,std::sqrt(reference/image)));
    }
    result.exposure_gain = scale;
  }
  const Eigen::Vector2d fitted(result.gain,result.bias);
  result.centered_prior_gradient = from_centered.transpose()*raw_prior*(fitted-prior);
  result.valid = true;
  return result;
}

// The brightness scale shared by all cameras is arbitrary: only their ratios and
// the ratio to recently stored patches are observable. Any small bias of the
// exposure ratio therefore accumulates without limit. Pull the common scale
// slowly back to 1; the per-frame affine fit absorbs the small mismatch with
// older patches, and the ratios between cameras are unchanged.
inline void relaxCommonGain(std::vector<double> &gains)
{
  double mean_log = 0;
  for (double gain : gains)
  {
    if (!std::isfinite(gain) || gain <= 0) return;
    mean_log += std::log(gain)/gains.size();
  }
  const double factor = std::exp(-sphere::kCommonGainRelaxation*mean_log);
  for (double &gain : gains) gain *= factor;
}

// Temporal prior cost, dimensionless; callers scale it by the photometric variance.
inline double sphericalBrightnessPriorCost(double gain, double bias, double prior_gain, double prior_bias)
{
  return (gain-prior_gain)*(gain-prior_gain)/sphere::kGainVariance +
         (bias-prior_bias)*(bias-prior_bias)/sphere::kBiasVariance;
}
