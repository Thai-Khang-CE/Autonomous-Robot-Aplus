#pragma once

#include <cmath>
#include <cstdint>

namespace robot_aplus::diagnostics
{
constexpr double kPi = 3.14159265358979323846;

struct Pose
{
  double x;
  double y;
  double yaw;
  std::uint64_t epoch;
  std::int64_t sim_ns;

  bool IsValid() const
  {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) &&
           std::abs(yaw) <= kPi && sim_ns >= 0;
  }
};

struct Limits
{
  double yaw_rad;
  double distance_m;
  std::int64_t pose_gap_sim_ns;
  double physical_yaw_radps;

  bool AreValid() const
  {
    return yaw_rad > 0 && yaw_rad < 0.27 && distance_m > 0 && distance_m < 0.10 &&
           pose_gap_sim_ns > 0 && std::isfinite(physical_yaw_radps) &&
           physical_yaw_radps > 0 && physical_yaw_radps * (pose_gap_sim_ns / 1e9) < kPi;
  }
};

enum class StopReason
{
  None,
  InvalidObservation,
  ClockDiscontinuity,
  SimulatorInactive,
  LeaseExpiry,
  ScheduledFallback,
  PoseGap,
  PoseDiscontinuity,
  Excursion,
};

class ExcursionGuard
{
public:
  explicit ExcursionGuard(Limits limits) : limits_(limits) {}

  bool Arm(const Pose &pose, std::int64_t wall_ns, std::int64_t deadline_ns, bool acknowledged)
  {
    if (armed_ || reason_ != StopReason::None || !limits_.AreValid() || !pose.IsValid() ||
        wall_ns < 0 || deadline_ns <= wall_ns || !acknowledged) {
      return false;
    }
    anchor_ = last_pose_ = pose;
    deadline_ns_ = deadline_ns;
    last_wall_ns_ = wall_ns;
    armed_ = true;
    return true;
  }

  bool Observe(const Pose &pose, std::int64_t wall_ns, bool paused = false,
               bool lease_expired = false, bool clock_stalled = false)
  {
    if (!armed_ || reason_ != StopReason::None) {
      return false;
    }
    reason_ = Evaluate(pose, wall_ns, paused, lease_expired, clock_stalled);
    if (reason_ != StopReason::None) {
      return false;
    }
    last_pose_ = pose;
    last_wall_ns_ = wall_ns;
    return true;
  }

  StopReason Reason() const { return reason_; }

private:
  StopReason Evaluate(const Pose &pose, std::int64_t wall_ns, bool paused,
                      bool lease_expired, bool clock_stalled)
  {
    if (!pose.IsValid() || wall_ns < last_wall_ns_) {
      return StopReason::InvalidObservation;
    }
    if (pose.epoch != anchor_.epoch || pose.sim_ns < last_pose_.sim_ns) {
      return StopReason::ClockDiscontinuity;
    }
    if (paused || clock_stalled) {
      return StopReason::SimulatorInactive;
    }
    if (lease_expired) {
      return StopReason::LeaseExpiry;
    }
    if (wall_ns >= deadline_ns_) {
      return StopReason::ScheduledFallback;
    }
    const auto dt_ns = pose.sim_ns - last_pose_.sim_ns;
    if (dt_ns > limits_.pose_gap_sim_ns) {
      return StopReason::PoseGap;
    }
    const auto yaw_step = std::remainder(pose.yaw - last_pose_.yaw, 2 * kPi);
    if (std::abs(yaw_step) > limits_.physical_yaw_radps * (dt_ns / 1e9) + 1e-12) {
      return StopReason::PoseDiscontinuity;
    }
    yaw_from_anchor_ += yaw_step;
    if (std::abs(yaw_from_anchor_) >= limits_.yaw_rad ||
        std::hypot(pose.x - anchor_.x, pose.y - anchor_.y) >= limits_.distance_m) {
      return StopReason::Excursion;
    }
    return StopReason::None;
  }

  const Limits limits_;
  Pose anchor_{};
  Pose last_pose_{};
  std::int64_t deadline_ns_{};
  std::int64_t last_wall_ns_{};
  double yaw_from_anchor_{};
  bool armed_{false};
  StopReason reason_{StopReason::None};
};
}
