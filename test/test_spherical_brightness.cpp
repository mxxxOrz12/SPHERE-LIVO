// Standalone checks for include/spherical_brightness_model.h (Eigen only).
//   g++ -std=c++17 -I include -I /usr/include/eigen3 test/test_spherical_brightness.cpp -o t && ./t
#include "spherical_brightness_model.h"
#include <cstdio>
#include <cstdlib>
#include <random>

// Long walk: references are stored with the current gain, and later images are
// fitted against them. Returns gain * exposure at the end; 1 is ideal.
static double walk(bool exposure_scale, double final_exposure)
{
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> scene(20, 200);
  std::normal_distribution<double> noise(0, 12); // image noise plus misalignment
  double gain = 1, bias = 0, exposure = 1;
  for (int frame = 0; frame < 600; ++frame)
  {
    const double previous = exposure;
    exposure = 1 + (final_exposure - 1) * (frame + 1) / 600.0;
    std::vector<std::pair<double, double>> samples;
    for (int i = 0; i < 1600; ++i)
    {
      const double s = scene(rng);
      samples.emplace_back(exposure * s + noise(rng), gain * (previous * s + noise(rng)) + bias);
    }
    const auto fit = fitSphericalBrightness(samples, std::vector<double>(samples.size(), 1.0), gain, bias, 1000, 20);
    if (!fit.valid) return -1;
    gain = exposure_scale ? fit.exposure_gain : fit.gain;
    bias = exposure_scale ? 0.0 : fit.bias;
  }
  return gain * exposure;
}

int main()
{
  int failures = 0;
  const auto check = [&](bool ok, const char *what, double value)
  { std::printf("%s: %s (%.3f)\n", ok ? "ok" : "FAIL", what, value); failures += !ok; };
  for (double e : {1.0, 0.6, 1.5})
  {
    const double v = walk(true, e);
    check(std::abs(v - 1) < 0.1, "exposure ratio keeps the scale", v);
  }
  const double shrunk = walk(false, 1.0);
  check(shrunk < 0.7, "least-squares gain shrinks (the reason for exposure_scale)", shrunk);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
