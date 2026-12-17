// Simulator-side command lease and independent emergency stop.
#include "command_source_deadline.hh"
#include "excursion_guard.hh"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <charconv>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <cmath>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <mutex>
#include <string>
#include <thread>
#include <sys/syscall.h>
#include <unistd.h>
#include <time.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace robot_aplus
{
class CommandWatchdog final : public gz::sim::System,
                              public gz::sim::ISystemConfigure,
                              public gz::sim::ISystemConfigurePriority,
                              public gz::sim::ISystemPreUpdate,
                              public gz::sim::ISystemReset
{
public:
  ~CommandWatchdog() override
  {
    LifecycleMarker("plugin_destructor_enter");
    StopTrace();
std::cerr << "watchdog_lifecycle event=destroy pid=" << getpid()
              << " entity=" << model_ << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
    LifecycleMarker("plugin_destructor_body_pre_close");
    CloseLifecycleTrace();
  }

  // DiffDrive uses priority 0. Override its wheel targets in the same PreUpdate phase.
  PriorityType ConfigurePriority() override { return 10; }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& events) override
  {
    const gz::sim::Model model(entity);
    left_ = model.JointByName(ecm, "left_wheel_joint");
    right_ = model.JointByName(ecm, "right_wheel_joint");
    const std::string prefix = "/model/" + model.Name(ecm);
    model_ = entity;
    OpenLifecycleTrace();
    StartTrace();
    const char* callbackTiming = std::getenv("ROBOT_APLUS_WATCHDOG_CALLBACK_TIMING");
    callback_timing_ = !trace_path_.empty() && callbackTiming && std::string(callbackTiming) == "1";
    const char* statusTiming = std::getenv("ROBOT_APLUS_WATCHDOG_STATUS_TIMING");
    status_timing_ = !trace_path_.empty() && statusTiming && std::string(statusTiming) == "1";
    Trace("configure", "configured_pending", 0);
    qualification_ = sdf->Get<bool>("motion_qualification", false).first;
    navigation_qualification_ = sdf->Get<bool>("navigation_qualification", false).first;
    benchmark_navigation_ = sdf->Get<bool>("benchmark_navigation", false).first;
    source_created_boundary_ns_ = MonotonicNs(Clock::now());
    bool source_config_valid = true;
    if (const char* setting = std::getenv("ROBOT_APLUS_SOURCE_DEADLINE_NS")) {
      source_stamps_enabled_ = true;
      const std::string input(setting);
      const auto parsed = std::from_chars(input.data(), input.data() + input.size(),
                                          source_deadline_ns_);
      source_config_valid = benchmark_navigation_ && !boot_id_.empty() &&
          parsed.ec == std::errc{} && parsed.ptr == input.data() + input.size() &&
          source_deadline_ns_ >= 0 && source_deadline_ns_ < 300'000'000;
    }
    bridge_loss_trial_ = std::getenv("ROBOT_APLUS_ROTATION_BRIDGE_LOSS") != nullptr;
    if (const char* guard = std::getenv("ROBOT_APLUS_ROTATION_GUARD")) {
      source_config_valid = source_config_valid && benchmark_navigation_ &&
          source_stamps_enabled_ && std::string(guard) == "1" && !trace_path_.empty();
      // The discontinuity check rejects overspeed samples. It does not establish
      // a physical upper rate bound for the powered chassis.
      rotation_guard_.emplace(diagnostics::Limits{0.215, 0.08, 1'000'000, 3.0});
      rotation_guard_events_ = &events;
      rotation_guard_zero_trip_probe_ = std::getenv("ROBOT_APLUS_ROTATION_GUARD_ZERO_TRIP") != nullptr;
      source_config_valid = source_config_valid &&
          (!rotation_guard_zero_trip_probe_ || source_deadline_ns_ == 0);
    }
    if (!rotation_guard_ && std::getenv("ROBOT_APLUS_ROTATION_GUARD_ZERO_TRIP")) {
      source_config_valid = false;
    }
    source_config_valid = source_config_valid &&
        (!bridge_loss_trial_ || (rotation_guard_ && source_deadline_ns_ == 140'000'000 &&
                                 !rotation_guard_zero_trip_probe_));
    const unsigned int enabled_modes = static_cast<unsigned int>(qualification_) +
        static_cast<unsigned int>(navigation_qualification_) +
        static_cast<unsigned int>(benchmark_navigation_);
    Trace("qualification_mode", benchmark_navigation_ ? "benchmark_navigation" :
          navigation_qualification_ ? "navigation_qualification" :
          qualification_ ? "motion_qualification" : "disarmed_only", 0);
    drive_ = node_.Advertise<gz::msgs::Twist>(prefix + "/guarded_cmd_vel");
    status_ = node_.Advertise<gz::msgs::StringMsg>(prefix + "/command_watchdog/status");
    const bool subscribed = node_.Subscribe(prefix + "/cmd_vel", &CommandWatchdog::OnCommand, this);
    const bool advertised = node_.Advertise(prefix + "/command_watchdog/estop",
                                            &CommandWatchdog::OnEmergencyStop, this);
    const bool armAdvertised = node_.Advertise(prefix + "/command_watchdog/arm_qualification",
                                               &CommandWatchdog::OnArm, this);
    const bool eventAdvertised = node_.Advertise(prefix + "/command_watchdog/stop_event",
                                                &CommandWatchdog::OnStopEvent, this);
    const bool deadlineAdvertised = !benchmark_navigation_ ||
        node_.Advertise(prefix + "/command_watchdog/schedule_stop",
                       &CommandWatchdog::OnScheduleStop, this);
    configured_ = source_config_valid && enabled_modes <= 1 && deadlineAdvertised &&
                  subscribed && advertised && armAdvertised && eventAdvertised &&
                  drive_.Valid() && status_.Valid() &&
                  left_ != gz::sim::kNullEntity && right_ != gz::sim::kNullEntity;
    std::cerr << "watchdog_lifecycle event=configure pid=" << getpid()
              << " entity=" << model_ << " configured=" << configured_ << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
    LifecycleMarker("diagnostic_ready", std::string("\"configured\":") +
                    (configured_ ? "true" : "false") +
                    ",\"motion_qualification\":" +
                    (qualification_ ? "true" : "false") +
                    ",\"navigation_qualification\":" +
                    (navigation_qualification_ ? "true" : "false") +
                    ",\"benchmark_navigation\":" +
                    (benchmark_navigation_ ? "true" : "false"));
  }

  void Reset(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::cerr << "watchdog_lifecycle event=reset pid=" << getpid()
              << " entity=" << model_ << " sim_ns=" << info.simTime.count() << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
    ++epoch_;
    sim_ns_.store(info.simTime.count());
    navigation_anchor_valid_ = false;
    benchmark_started_sim_ns_ = 0;
    Trace("reset", "reset", info.simTime.count());
    latched_ = "reset";
    ZeroWheelTargets(ecm);
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    sim_ns_.store(info.simTime.count());
    if (info.paused && has_command_ && ever_running_ && latched_.empty()) latched_ = "paused";
    if (has_command_ && ever_running_ && now - last_step_ > timeout_ && latched_.empty()) {
      std::cerr << "watchdog_health event=simulator_stalled pid=" << getpid()
                << " entity=" << model_ << " wall="
                << std::chrono::duration<double>(now.time_since_epoch()).count()
                << " gap_ms="
                << std::chrono::duration<double, std::milli>(now - last_step_).count()
                << " sim_ns=" << info.simTime.count()
                << " paused=" << info.paused << std::endl;
      latched_ = "simulator_stalled";
    }
    last_step_ = now;
    ever_running_ = ever_running_ || !info.paused;
    if (has_command_ && now - received_ > timeout_ && latched_.empty()) {
      std::cerr << "watchdog_health event=expired pid=" << getpid()
                << " entity=" << model_ << " wall="
                << std::chrono::duration<double>(now.time_since_epoch()).count()
                << " command_age_ms="
                << std::chrono::duration<double, std::milli>(now - received_).count()
                << " sim_ns=" << info.simTime.count()
                << " paused=" << info.paused << std::endl;
      Trace("watchdog_expired", "expired", info.simTime.count(),
            std::chrono::duration<double, std::milli>(now - received_).count());
      latched_ = "expired";
    }

    CheckScheduledStop(now);
    CheckSourceDeadline(now);
    const auto pose = gz::sim::worldPose(model_, ecm);
    if (rotation_guard_ && armed_ && scheduled_stop_ns_ != 0 && !rotation_guard_finished_ &&
        (rotation_guard_active_ || latched_.empty())) {
      const diagnostics::Pose sample{pose.Pos().X(), pose.Pos().Y(), pose.Rot().Yaw(),
                                    epoch_.load(), info.simTime.count()};
      const auto wallNs = MonotonicNs(now);
      if (!rotation_guard_active_) {
        rotation_guard_active_ = rotation_guard_->Arm(sample, wallNs, scheduled_stop_ns_, true);
        if (rotation_guard_active_) {
          rotation_guard_bound_sim_ns_ = sample.sim_ns;
          Trace("rotation_guard_bound", std::to_string(scheduled_stop_ns_), info.simTime.count());
        }
      }
      auto guardSample = sample;
      if (rotation_guard_zero_trip_probe_ && rotation_guard_active_ &&
          sample.sim_ns - rotation_guard_bound_sim_ns_ >= 20'000'000) {
        guardSample.yaw = std::remainder(sample.yaw + 0.216, 2.0 * diagnostics::kPi);
      }
      if (!rotation_guard_active_ || !rotation_guard_->Observe(guardSample, wallNs)) {
        rotation_guard_finished_ = true;
        const auto reason = rotation_guard_->Reason();
        if (reason != diagnostics::StopReason::ScheduledFallback) {
          if (latched_.empty()) latched_ = "rotation_guard";
          Trace("rotation_guard_latched", std::to_string(static_cast<int>(reason)),
                info.simTime.count());
          ZeroWheelTargets(ecm);
          Trace("rotation_guard_simulator_stop", rotation_guard_zero_trip_probe_ ? "probe" : "guard",
                info.simTime.count());
          rotation_guard_events_->Emit<gz::sim::events::Pause>(true);
          rotation_guard_events_->Emit<gz::sim::events::Stop>();
        }
      }
    }
    constexpr int64_t kMaximumBenchmarkEpisodeNs = 120LL * 1'000'000'000LL;
    if (armed_ && benchmark_navigation_ && latched_.empty() &&
        info.simTime.count() - benchmark_started_sim_ns_ >= kMaximumBenchmarkEpisodeNs) {
      Trace("episode_timeout", "episode_timeout", info.simTime.count());
      latched_ = "episode_timeout";
    }
    if (armed_ && navigation_qualification_ && !navigation_anchor_valid_) {
      if (!std::isfinite(pose.Pos().X()) || !std::isfinite(pose.Pos().Y()) ||
          !std::isfinite(pose.Rot().Yaw())) {
        latched_ = "qualification_invalid_anchor";
      } else {
        navigation_anchor_x_ = pose.Pos().X();
        navigation_anchor_y_ = pose.Pos().Y();
        navigation_anchor_yaw_ = pose.Rot().Yaw();
        navigation_anchor_valid_ = true;
        Trace("navigation_anchor", "navigation_qualification", info.simTime.count());
      }
    }
    bool outside_qualification_boundary = false;
    if (armed_ && latched_.empty()) {
      const bool invalid_pose = !std::isfinite(pose.Pos().X()) ||
                                !std::isfinite(pose.Pos().Y()) ||
                                !std::isfinite(pose.Rot().Yaw());
      if (navigation_qualification_) {
        const double yaw_delta = std::remainder(
            pose.Rot().Yaw() - navigation_anchor_yaw_, 2.0 * std::acos(-1.0));
        outside_qualification_boundary =
            !navigation_anchor_valid_ || now - armed_at_ > std::chrono::seconds(2) ||
            invalid_pose ||
            std::hypot(pose.Pos().X() - navigation_anchor_x_,
                       pose.Pos().Y() - navigation_anchor_y_) > 0.09 ||
            std::abs(yaw_delta) > 0.12;
      } else if (qualification_) {
        outside_qualification_boundary =
            now - armed_at_ > std::chrono::seconds(2) || invalid_pose ||
            std::hypot(pose.Pos().X(), pose.Pos().Y()) > 0.09 ||
            std::abs(pose.Rot().Yaw()) > 0.12;
      }
    }
    if (outside_qualification_boundary) latched_ = "qualification_boundary";

    const char* state = !configured_ ? "configuration_fault" :
                        !latched_.empty() ? latched_.c_str() :
                        info.paused ? "paused" :
                        !has_command_ ? "awaiting_command" :
                        !armed_ ? "zero_only" : "leased";
    const bool can_drive = configured_ && latched_.empty() && !info.paused &&
                           has_command_ && armed_;
    const bool outsidePoweredWindow = bridge_loss_trial_ && scheduled_stop_ns_ != 0 &&
        MonotonicNs(now) >= scheduled_stop_ns_ - 700'000'000LL;
    if (outsidePoweredWindow && latched_.empty()) {
      latched_ = "rotation_command_window";
      Trace("rotation_command_window", latched_, info.simTime.count());
    }
    if (!can_drive || outsidePoweredWindow || IsZero(command_)) ZeroWheelTargets(ecm);
    if (rotation_guard_active_) {
      const diagnostics::Pose observed{pose.Pos().X(), pose.Pos().Y(), pose.Rot().Yaw(),
                                       epoch_.load(), info.simTime.count()};
      Trace("rotation_guard_pose", state, info.simTime.count(), -1.0,
            0, 0, 0, 0, 0, 0, -1, -1, 0, &observed,
            WheelIsZero(ecm, left_) && WheelIsZero(ecm, right_));
    }
    if (latched_ == "source_deadline" && !source_zero_traced_ &&
        WheelIsZero(ecm, left_) && WheelIsZero(ecm, right_)) {
      source_zero_traced_ = true;
      Trace("source_deadline_targets_zero", latched_, info.simTime.count());
    }

    if (now - last_publish_ >= std::chrono::milliseconds(20)) {
      drive_.Publish(can_drive && !outsidePoweredWindow ? command_ : gz::msgs::Twist{});
      last_publish_ = now;
    }
    const bool status_state_changed = last_status_state_ != state;
    if (status_state_changed || now - last_status_ >= std::chrono::milliseconds(20)) {
      const bool zero = WheelIsZero(ecm, left_) && WheelIsZero(ecm, right_);
      gz::msgs::StringMsg message;
      const auto sim = std::chrono::duration<double>(info.simTime).count();
      const auto wall = std::chrono::duration<double>(now.time_since_epoch()).count();
      message.set_data(std::string(state) + (zero ? " wheel_targets_zero=true" :
                                                   " wheel_targets_zero=false") +
                       " sim=" + std::to_string(sim) + " wall=" + std::to_string(wall) +
                       " boot=" + boot_id_ + " epoch=" + std::to_string(epoch_.load()) +
                       " pid=" + std::to_string(getpid()) +
                       " x=" + std::to_string(pose.Pos().X()) +
                       " y=" + std::to_string(pose.Pos().Y()) +
                       " yaw=" + std::to_string(pose.Rot().Yaw()) +
                       " stop_event=" + (stop_event_.empty() ? "none" : stop_event_) +
                       " stop_received_wall=" + std::to_string(stop_received_wall_));
      if (status_timing_) {
        const auto statusSequence = ++status_publish_sequence_;
        Trace("status_publish_call", state, info.simTime.count(), -1.0,
              0, 0, 0, statusSequence);
        const auto operationStarted = Clock::now();
        const auto operationCpuStartedNs = ThreadCpuNowNs();
        status_.Publish(message);
        const auto operationCpuFinishedNs = ThreadCpuNowNs();
        const auto operationFinished = Clock::now();
        const auto operationStartedNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            operationStarted.time_since_epoch()).count();
        const auto operationFinishedNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            operationFinished.time_since_epoch()).count();
        Trace("status_publish_return", state, info.simTime.count(), -1.0,
              0, 0, 0, statusSequence, operationStartedNs, operationFinishedNs,
              operationCpuStartedNs, operationCpuFinishedNs);
      } else {
        status_.Publish(message);
      }
      last_status_ = now;
      last_status_state_ = state;
    }
  }

private:
  using Clock = std::chrono::steady_clock;

  static int64_t ThreadCpuNowNs()
  {
    struct timespec value{};
    if (::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value) != 0) return -1;
    return static_cast<int64_t>(value.tv_sec) * 1'000'000'000LL + value.tv_nsec;
  }

  static bool IsZero(const gz::msgs::Twist& message)
  {
    return message.linear().x() == 0.0 && message.angular().z() == 0.0;
  }

  static int64_t MonotonicNs(Clock::time_point value)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        value.time_since_epoch()).count();
  }

  void CheckSourceDeadline(Clock::time_point now)
  {
    if (armed_ && latched_.empty() &&
        SourceDeadlineElapsed(last_source_ns_, MonotonicNs(now), source_deadline_ns_)) {
      latched_ = "source_deadline";
      Trace("source_deadline_latched", latched_, sim_ns_.load(),
            (MonotonicNs(now) - last_source_ns_) / 1e6);
    }
  }

  bool AcceptSourceStamp(const gz::msgs::Twist& message, Clock::time_point now)
  {
    if (!source_stamps_enabled_) return true;
    if (!configured_ || !message.has_header() || !message.header().has_stamp()) return false;
    const auto &header = message.header();
    const auto &stamp = header.stamp();
    if (stamp.sec() < 0 || stamp.sec() > INT32_MAX ||
        stamp.nsec() < 0 || stamp.nsec() >= 1'000'000'000) return false;
    const std::string prefix = "monotonic:" + boot_id_ + ":";
    std::string owner;
    for (const auto &entry : header.data()) {
      if (entry.key() != "frame_id") continue;
      if (!owner.empty() || entry.value_size() != 1) return false;
      owner = entry.value(0);
      if (owner.compare(0, prefix.size(), prefix) != 0) return false;
    }
    int64_t pid = 0;
    if (owner.empty()) return false;
    const auto parsed = std::from_chars(owner.data() + prefix.size(),
                                        owner.data() + owner.size(), pid);
    if (parsed.ec != std::errc{} || parsed.ptr != owner.data() + owner.size() ||
        pid <= 0 || (source_owner_pid_ != 0 && pid != source_owner_pid_)) return false;
    const auto sourceNs = stamp.sec() * 1'000'000'000LL + stamp.nsec();
    const auto nowNs = MonotonicNs(now);
    const auto boundary = armed_ && !IsZero(message)
        ? MonotonicNs(armed_at_) : source_created_boundary_ns_;
    if (!SourceStampIsCurrent(sourceNs, nowNs, boundary, last_source_ns_,
                              source_deadline_ns_)) return false;
    source_owner_pid_ = pid;
    last_source_ns_ = sourceNs;
    Trace("source_command_accepted", "active", sim_ns_.load(), (nowNs - sourceNs) / 1e6,
          0, 0, 0, 0, 0, 0, -1, -1, sourceNs);
    return true;
  }

  void OnCommand(const gz::msgs::Twist& message)
  {
    // These optional timestamps precede the state lock. They are exported only
    // after acquiring it; a process killed while waiting can lose the pending event.
    const int64_t callbackEntryNs = callback_timing_ ?
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch()).count() : 0;
    const uint64_t callbackSequence = callback_timing_ ? ++command_callback_sequence_ : 0;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    const int64_t lockAcquiredNs = callback_timing_ ?
        std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() : 0;
    if (!latched_.empty()) {
      if (callback_timing_) {
        Trace("command_rejected_latched", latched_, sim_ns_.load(), -1.0,
              callbackEntryNs, lockAcquiredNs, callbackSequence);
      }
      return;
    }
    const double previousAge = has_command_ ?
        std::chrono::duration<double, std::milli>(now - received_).count() : -1.0;
    Trace("command_receive", "active", sim_ns_.load(), previousAge,
          callbackEntryNs, lockAcquiredNs, callbackSequence);
    if (has_command_ && now - received_ > timeout_) {
      Trace("watchdog_expired", "expired", sim_ns_.load(),
            std::chrono::duration<double, std::milli>(now - received_).count());
      latched_ = "expired";
      return;
    }
    CheckScheduledStop(now);
    CheckSourceDeadline(now);
    if (!latched_.empty()) return;
    const double linear = message.linear().x();
    const double angular = message.angular().z();
    const double maximumLinear = benchmark_navigation_ ? 0.25 : 0.03;
    const double maximumAngular = benchmark_navigation_ ? 0.7 :
        (qualification_ || navigation_qualification_) ? 0.08 : 0.0;
    if (!(linear >= 0.0 && linear <= maximumLinear &&
          std::abs(angular) <= maximumAngular) ||
        message.linear().y() != 0.0 || message.linear().z() != 0.0 ||
        message.angular().x() != 0.0 || message.angular().y() != 0.0 ||
        (!armed_ && !IsZero(message))) {
      latched_ = "invalid_command";
      return;
    }
    if (rotation_guard_ && !IsZero(message) &&
        (!rotation_guard_active_ || linear != 0.0 || std::abs(angular) > 0.15 ||
         (bridge_loss_trial_ && MonotonicNs(now) >= scheduled_stop_ns_ - 700'000'000LL))) {
      latched_ = "rotation_guard_command_refused";
      Trace("rotation_guard_latched", latched_, sim_ns_.load());
      return;
    }
    if ((source_stamps_enabled_ && source_deadline_ns_ == 0 && !IsZero(message)) ||
        !AcceptSourceStamp(message, now)) {
      latched_ = "invalid_command_source";
      Trace("source_command_rejected", latched_, sim_ns_.load());
      return;
    }
    command_ = message;
    received_ = now;
    has_command_ = true;
    Trace("lease_refresh", "active", sim_ns_.load(), 0.0,
          callbackEntryNs, lockAcquiredNs, callbackSequence);
  }

  bool OnArm(const gz::msgs::Boolean& request, gz::msgs::Boolean& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (request.data() &&
        (!rotation_guard_ || source_deadline_ns_ == 0 || scheduled_stop_ns_ > MonotonicNs(now)) &&
        !SourceDeadlineElapsed(last_source_ns_, MonotonicNs(now), source_deadline_ns_) &&
        (qualification_ || navigation_qualification_ || benchmark_navigation_) &&
        configured_ && has_command_ &&
        IsZero(command_) && !armed_ && latched_.empty() && Clock::now() - received_ <= timeout_) {
      armed_at_ = now;
      benchmark_started_sim_ns_ = sim_ns_.load();
      armed_ = true;
      Trace("armed", "armed", sim_ns_.load());
      response.set_data(true);
    }
    return true;
  }

  bool OnEmergencyStop(const gz::msgs::Boolean& request, gz::msgs::Boolean& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Trace("estop_service_enter", request.data() ? "request_stop" : "read_only_probe", sim_ns_.load());
    if (request.data()) {
      Trace("estop_request", "emergency_stop", sim_ns_.load());
      latched_ = "emergency_stop";
    }
    response.set_data(latched_ == "emergency_stop");
    Trace("estop_service_return", response.data() ? "latched" : "not_latched", sim_ns_.load());
    return true;
  }

  bool OnStopEvent(const gz::msgs::StringMsg& request, gz::msgs::StringMsg& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    CheckScheduledStop(Clock::now());
    if (request.data().empty() || request.data().size() > 64) {
      response.set_data("invalid_stop_event");
      return true;
    }
    stop_event_ = request.data();
    Trace("stop_request_received", request.data(), sim_ns_.load(),
          has_command_ ? std::chrono::duration<double, std::milli>(Clock::now() - received_).count() : -1.0);
    stop_received_wall_ = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    latched_ = "emergency_stop";
    response.set_data(stop_event_);
    return true;
  }

  bool OnScheduleStop(const gz::msgs::StringMsg& request, gz::msgs::StringMsg& response)
  {
    const auto& input = request.data();
    int64_t deadlineNs = 0;
    const auto parsed = std::from_chars(input.data(), input.data() + input.size(), deadlineNs);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    const auto currentNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count();
    if (parsed.ec != std::errc{} || parsed.ptr != input.data() + input.size() ||
        !configured_ || !benchmark_navigation_ || (!armed_ && !rotation_guard_) ||
        !latched_.empty() || !has_command_ || !IsZero(command_) || now - received_ > timeout_ ||
        scheduled_stop_ns_ != 0 || deadlineNs <= currentNs + 50000000LL ||
        deadlineNs > currentNs + 3000000000LL) {
      response.set_data("schedule_rejected");
      return true;
    }
    scheduled_stop_ns_ = deadlineNs;
    Trace("scheduled_stop_accepted", std::to_string(deadlineNs), sim_ns_.load());
    response.set_data(input);
    return true;
  }

  void CheckScheduledStop(Clock::time_point now)
  {
    if (scheduled_stop_ns_ == 0 || !latched_.empty()) return;
    const auto wallNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count();
    if (wallNs < scheduled_stop_ns_) return;
    latched_ = "emergency_stop";
    Trace("scheduled_stop_latched", std::to_string(scheduled_stop_ns_), sim_ns_.load());
  }

  void StartTrace()
  {
    const char* path = std::getenv("ROBOT_APLUS_GZ_TRACE_PATH");
    if (!path || !*path) return;
    trace_path_ = path;
    std::ifstream boot("/proc/sys/kernel/random/boot_id");
    std::getline(boot, boot_id_);
    trace_thread_ = std::thread([this]() {
      writer_tid_.store(static_cast<int64_t>(::syscall(SYS_gettid)));
      LifecycleMarker("writer_thread_started", "\"writer_tid\":" +
                      std::to_string(writer_tid_.load()));
      std::ofstream out(trace_path_, std::ios::app);
      std::unique_lock<std::mutex> lock(trace_mutex_);
      while (true) {
        trace_cv_.wait(lock, [this]() { return trace_stopping_ || !trace_queue_.empty(); });
        std::deque<std::string> batch;
        batch.swap(trace_queue_);
        const bool stopping = trace_stopping_;
        lock.unlock();
        if (stopping) {
          LifecycleMarker("writer_stop_observed", "\"batch_size\":" +
                          std::to_string(batch.size()));
        }
        for (const auto &row : batch) out << row << '\n';
        if (!batch.empty()) out.flush();
        lock.lock();
        if (stopping) {
          lock.unlock();
          LifecycleMarker("writer_loop_exit", std::string("\"stream_good\":") +
                          (out.good() ? "true" : "false"));
          break;
        }
      }
    });
  }
  void StopTrace()
  {
    if (!trace_thread_.joinable()) return;
    LifecycleMarker("trace_stop_enter", "\"writer_tid\":" +
                    std::to_string(writer_tid_.load()));
    { std::lock_guard<std::mutex> lock(trace_mutex_); trace_stopping_ = true; }
    trace_cv_.notify_one();
    LifecycleMarker("trace_stop_requested", "\"writer_tid\":" +
                    std::to_string(writer_tid_.load()));
    LifecycleMarker("writer_join_begin", "\"writer_tid\":" +
                    std::to_string(writer_tid_.load()));
    trace_thread_.join();
    LifecycleMarker("writer_join_end", "\"writer_tid\":" +
                    std::to_string(writer_tid_.load()));
    LifecycleMarker("summary_write_begin");
    std::ofstream summary(trace_path_ + ".summary.json");
    summary << "{\"pid\":" << getpid() << ",\"boot_id\":\"" << boot_id_
            << "\",\"written_through_sequence\":" << trace_sequence_.load()
            << ",\"dropped\":" << trace_dropped_.load()
            << ",\"writer_joined\":true}" << std::endl;
    summary.close();
    LifecycleMarker("summary_write_end", std::string("\"summary_good\":") +
                    (summary.good() ? "true" : "false"));
    std::cerr << "watchdog_trace_summary pid=" << getpid()
              << " dropped=" << trace_dropped_.load() << std::endl;
    LifecycleMarker("trace_stop_return");
  }

  void OpenLifecycleTrace()
  {
    std::ifstream boot("/proc/sys/kernel/random/boot_id");
    if (!std::getline(boot, boot_id_)) boot_id_.clear();
    const char* path = std::getenv("ROBOT_APLUS_LIFECYCLE_TRACE_PATH");
    if (!path || !*path) return;
    lifecycle_path_ = path;
    lifecycle_fd_ = ::open(path, O_WRONLY | O_CREAT | O_EXCL | O_APPEND | O_CLOEXEC, 0600);
    if (lifecycle_fd_ < 0) {
      std::cerr << "watchdog_lifecycle_marker_error event=open errno=" << errno << std::endl;
      return;
    }
    LifecycleMarker("diagnostic_channel_open", "\"version\":\"shutdown_diag_v1\"");
  }

  void LifecycleMarker(const char* event, const std::string& fields = "")
  {
    if (lifecycle_fd_ < 0) return;
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    timespec now{};
    if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
      std::cerr << "watchdog_lifecycle_marker_error event=clock errno=" << errno << std::endl;
      return;
    }
    const auto sequence = ++lifecycle_sequence_;
    const int64_t monotonicNs = static_cast<int64_t>(now.tv_sec) * 1000000000LL + now.tv_nsec;
    std::ostringstream row;
    row << "{\"version\":\"shutdown_diag_v1\",\"sequence\":" << sequence
        << ",\"event\":\"" << event << "\",\"clock\":\"CLOCK_MONOTONIC\""
        << ",\"monotonic_ns\":" << monotonicNs << ",\"boot_id\":\"" << boot_id_
        << "\",\"pid\":" << getpid() << ",\"tid\":" << ::syscall(SYS_gettid);
    if (!fields.empty()) row << "," << fields;
    row << "}\n";
    const auto line = row.str();
    size_t written = 0;
    while (written < line.size()) {
      const auto result = ::write(lifecycle_fd_, line.data() + written, line.size() - written);
      if (result < 0 && errno == EINTR) continue;
      if (result <= 0) {
        std::cerr << "watchdog_lifecycle_marker_error event=" << event
                  << " errno=" << errno << " written=" << written << std::endl;
        return;
      }
      written += static_cast<size_t>(result);
    }
    if (std::string(event) == "diagnostic_ready" && ::fdatasync(lifecycle_fd_) != 0) {
      std::cerr << "watchdog_lifecycle_marker_error event=diagnostic_ready_sync errno="
                << errno << std::endl;
    }
  }

  void CloseLifecycleTrace()
  {
    if (lifecycle_fd_ >= 0) {
      ::close(lifecycle_fd_);
      lifecycle_fd_ = -1;
    }
  }

  void Trace(const char* event, const std::string& state, int64_t simNs, double ageMs = -1.0,
             int64_t callbackEntryNs = 0, int64_t lockAcquiredNs = 0,
             uint64_t callbackSequence = 0, uint64_t statusSequence = 0,
             int64_t operationStartedNs = 0, int64_t operationFinishedNs = 0,
             int64_t operationCpuStartedNs = -1, int64_t operationCpuFinishedNs = -1,
             int64_t sourceStampNs = 0, const diagnostics::Pose* observedPose = nullptr,
             bool wheelTargetsZero = false)
  {
    if (trace_path_.empty()) return;
    const auto now = Clock::now();
    const auto wallNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count();
    const auto seq = ++trace_sequence_;
    std::ostringstream row;
    row << "{\"event\":\"" << event << "\",\"sequence\":" << seq
        << ",\"clock\":\"CLOCK_MONOTONIC\",\"monotonic_ns\":" << wallNs
        << ",\"boot_id\":\"" << boot_id_ << "\",\"pid\":" << getpid()
        << ",\"epoch\":" << epoch_.load() << ",\"sim_ns\":" << simNs
        << ",\"state\":\"" << state << "\",\"command_age_ms\":" << ageMs;
    if (sourceStampNs > 0) row << ",\"source_stamp_monotonic_ns\":" << sourceStampNs;
    if (callbackEntryNs != 0) {
      row << ",\"callback_entry_monotonic_ns\":" << callbackEntryNs
          << ",\"state_lock_acquired_monotonic_ns\":" << lockAcquiredNs
          << ",\"callback_sequence\":" << callbackSequence
          << ",\"tid\":" << ::syscall(SYS_gettid);
      if (std::string(event) == "lease_refresh") {
        row << ",\"lease_received_monotonic_ns\":" << lockAcquiredNs;
      }
    }
    if (statusSequence != 0) {
      row << ",\"status_sequence\":" << statusSequence
          << ",\"tid\":" << ::syscall(SYS_gettid);
    }
    if (operationStartedNs != 0 && operationFinishedNs >= operationStartedNs) {
      row << ",\"operation_started_monotonic_ns\":" << operationStartedNs
          << ",\"operation_finished_monotonic_ns\":" << operationFinishedNs
          << ",\"operation_wall_elapsed_ns\":" << operationFinishedNs - operationStartedNs;
    }
    if (operationCpuStartedNs >= 0 && operationCpuFinishedNs >= operationCpuStartedNs) {
      row << ",\"operation_thread_cpu_started_ns\":" << operationCpuStartedNs
          << ",\"operation_thread_cpu_finished_ns\":" << operationCpuFinishedNs
          << ",\"operation_thread_cpu_elapsed_ns\":"
          << operationCpuFinishedNs - operationCpuStartedNs;
    }
    if (observedPose != nullptr) {
      row << ",\"wheel_targets_zero\":" << (wheelTargetsZero ? "true" : "false");
      if (observedPose->IsValid()) {
        row.precision(17);
        row << ",\"x\":" << observedPose->x << ",\"y\":" << observedPose->y
            << ",\"yaw\":" << observedPose->yaw;
      }
    }
    row << "}";
    std::lock_guard<std::mutex> lock(trace_mutex_);
    if (trace_queue_.size() >= 4096) { ++trace_dropped_; return; }
    trace_queue_.push_back(row.str());
    trace_cv_.notify_one();
  }
  void ZeroWheelTargets(gz::sim::EntityComponentManager& ecm) const
  {
    for (const auto joint : {left_, right_}) {
      if (ecm.HasEntity(joint))
        ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(joint, {0.0});
    }
  }

  static bool WheelIsZero(const gz::sim::EntityComponentManager& ecm, gz::sim::Entity joint)
  {
    const auto* command = ecm.Component<gz::sim::components::JointVelocityCmd>(joint);
    return command && command->Data().size() == 1 && command->Data().front() == 0.0;
  }

  std::string trace_path_;
  std::string boot_id_;
  std::string lifecycle_path_;
  std::optional<diagnostics::ExcursionGuard> rotation_guard_;
  gz::sim::EventManager* rotation_guard_events_{nullptr};
  int64_t rotation_guard_bound_sim_ns_{0};
  bool rotation_guard_zero_trip_probe_{false};
  bool rotation_guard_active_{false};
  bool bridge_loss_trial_{false};
  bool rotation_guard_finished_{false};
  bool source_stamps_enabled_{false};
  bool source_zero_traced_{false};
  int64_t source_created_boundary_ns_{0};
  int64_t source_deadline_ns_{0};
  int64_t last_source_ns_{0};
  int64_t source_owner_pid_{0};
  bool callback_timing_{false};
  bool status_timing_{false};
  std::atomic<uint64_t> command_callback_sequence_{0};
  std::atomic<uint64_t> status_publish_sequence_{0};
  std::atomic<uint64_t> trace_sequence_{0};
  std::atomic<uint64_t> trace_dropped_{0};
  std::atomic<uint64_t> lifecycle_sequence_{0};
  std::atomic<int64_t> writer_tid_{0};
  std::atomic<int64_t> sim_ns_{0};
  std::atomic<uint64_t> epoch_{0};
  std::mutex trace_mutex_;
  std::mutex lifecycle_mutex_;
  int lifecycle_fd_{-1};
  std::condition_variable trace_cv_;
  std::deque<std::string> trace_queue_;
  bool trace_stopping_{false};
  std::thread trace_thread_;
  gz::sim::Entity model_{gz::sim::kNullEntity};
  gz::sim::Entity left_{gz::sim::kNullEntity};
  gz::sim::Entity right_{gz::sim::kNullEntity};
  std::mutex mutex_;
  gz::msgs::Twist command_;
  Clock::time_point armed_at_{};
  Clock::time_point received_{};
  Clock::time_point last_step_{};
  Clock::time_point last_publish_{};
  Clock::time_point last_status_{};
  std::string last_status_state_;
  const std::chrono::milliseconds timeout_{300};
  std::string latched_;
  std::string stop_event_;
  double stop_received_wall_{0.0};
  bool configured_{false};
  bool qualification_{false};
  bool navigation_qualification_{false};
  bool benchmark_navigation_{false};
  int64_t benchmark_started_sim_ns_{0};
  int64_t scheduled_stop_ns_{0};
  bool navigation_anchor_valid_{false};
  double navigation_anchor_x_{0.0};
  double navigation_anchor_y_{0.0};
  double navigation_anchor_yaw_{0.0};
  bool armed_{false};
  bool has_command_{false};
  bool ever_running_{false};
  gz::transport::Node::Publisher drive_;
  gz::transport::Node::Publisher status_;
  gz::transport::Node node_;
};
}  // namespace robot_aplus

GZ_ADD_PLUGIN(robot_aplus::CommandWatchdog, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemConfigurePriority,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
