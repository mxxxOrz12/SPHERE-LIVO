// Checks for include/start_gate.h (standard library only).
// Built by catkin when testing is enabled, or directly (one line):
//   g++ -std=c++14 -O2 -I include test/test_start_gate.cpp
#include "start_gate.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <set>
#include <vector>

int main()
{
  int failures = 0;
  const auto check = [&failures](bool ok, const char *what)
  { if (!ok) { ++failures; std::printf("FAIL: %s\n", what); } };
  const auto identity = [](double t) { return t; };

  // The start must not depend on how the topics interleave. Each topic keeps
  // its own order; transport delays are random.
  std::set<std::vector<double>> starts;
  std::set<size_t> discard_counts; // the FAST-LIVO2 rule, for comparison
  for (int trial = 0; trial < 500; ++trial)
  {
    std::mt19937 rng(trial);
    std::uniform_real_distribution<double> delay(0.0, 0.012);
    struct Event { double arrival, stamp; bool lidar; };
    std::vector<Event> events;
    double last = 0.0;
    for (int i = 0; i < 100; ++i)
    {
      const double stamp = 100.001 + 0.005 * i;
      last = std::max(last + 1e-9, stamp + delay(rng));
      events.push_back({last, stamp, false});
    }
    // One scan from 100.03 to 100.13, published when it is complete.
    events.push_back({100.13 + delay(rng), 100.03, true});
    std::sort(events.begin(), events.end(), [](const Event &a, const Event &b) { return a.arrival < b.arrival; });

    sphere::StartGate gate;
    std::deque<double> imu;
    size_t discard = 0;
    for (const auto &event : events)
    {
      if (event.lidar)
      {
        check(gate.onScan(event.stamp, event.stamp + 0.1), "the first scan opens the gate");
        gate.dropEarlyImu(imu, identity);
        continue;
      }
      if (gate.open()) ++discard;
      if (gate.acceptImu(event.stamp)) imu.push_back(event.stamp);
      gate.limitHeldImu(imu, identity);
    }
    starts.insert(std::vector<double>(imu.begin(), imu.end()));
    discard_counts.insert(discard);
    check(!imu.empty() && imu.front() > 100.03 && imu.front() < 100.0351, "IMU data starts with the first scan");
  }
  check(starts.size() == 1, "IMU data depends on arrival order");
  check(discard_counts.size() > 1, "the simulation no longer exercises the race");

  sphere::StartGate gate;
  check(!gate.acceptImage(5.0), "images wait for the first scan");
  gate.onScan(10.0, 10.1);
  check(!gate.onScan(20.0, 20.1) && gate.scanStart() == 10.0, "only the first scan sets the start");
  check(!gate.acceptImage(10.1) && gate.acceptImage(10.2), "images start after the first scan ends");
  check(!gate.acceptImu(10.0) && gate.acceptImu(10.01), "IMU data starts after the first scan starts");

  // Without LiDAR data the held messages stay bounded.
  sphere::StartGate closed;
  std::deque<double> held;
  for (int i = 0; i < 10000; ++i) { held.push_back(0.005 * i); closed.limitHeldImu(held, identity); }
  check(held.size() <= 1002, "held IMU messages are not bounded");

  if (failures) { std::printf("%d check(s) failed\n", failures); return EXIT_FAILURE; }
  std::printf("all start gate checks passed (discard rule: %zu different starts, this rule: 1)\n", discard_counts.size());
  return EXIT_SUCCESS;
}
