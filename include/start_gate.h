#pragma once

// Which IMU messages and images a run starts with.
//
// FAST-LIVO2 discards IMU messages and images until the first LiDAR scan has
// been received. The topics arrive on separate connections, so how many
// messages are lost depends on scheduling: two replays of one bag initialize
// gravity from slightly different IMU data and drift apart from the first
// pose. Here the decision depends on time stamps only: early messages are
// held, and once the first scan is known
//   - IMU messages after the START of the first scan are used,
//   - images after the END of the first scan are used.
namespace sphere
{
class StartGate
{
public:
  bool open() const { return open_; }
  double scanStart() const { return start_; }
  double scanEnd() const { return end_; }

  // Returns true for the scan that opens the gate.
  bool onScan(double start, double end)
  {
    if (open_) return false;
    start_ = start;
    end_ = end;
    open_ = true;
    return true;
  }

  // Before the gate opens IMU messages are held (see dropEarlyImu).
  bool acceptImu(double stamp) const { return !open_ || stamp > start_; }
  bool acceptImage(double stamp) const { return open_ && stamp > end_; }

  // Remove held IMU messages from before the first scan.
  template <typename Buffer, typename Stamp>
  void dropEarlyImu(Buffer &buffer, Stamp stamp) const
  {
    while (!buffer.empty() && !acceptImu(stamp(buffer.front()))) buffer.pop_front();
  }

  // Without LiDAR data, hold only recent IMU messages.
  template <typename Buffer, typename Stamp>
  void limitHeldImu(Buffer &buffer, Stamp stamp) const
  {
    if (open_) return;
    while (!buffer.empty() && stamp(buffer.back()) - stamp(buffer.front()) > kHoldSeconds) buffer.pop_front();
  }

private:
  static constexpr double kHoldSeconds = 5.0;
  bool open_ = false;
  double start_ = 0.0, end_ = 0.0;
};
} // namespace sphere
