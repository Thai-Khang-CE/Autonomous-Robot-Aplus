// Simulator-side command lease and independent emergency stop.
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <unistd.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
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
    std::cerr << "watchdog_lifecycle event=destroy pid=" << getpid()
              << " entity=" << model_ << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
  }

  // DiffDrive uses priority 0. Override its wheel targets in the same PreUpdate phase.
  PriorityType ConfigurePriority() override { return 10; }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
  {
    const gz::sim::Model model(entity);
    left_ = model.JointByName(ecm, "left_wheel_joint");
    right_ = model.JointByName(ecm, "right_wheel_joint");
    const std::string prefix = "/model/" + model.Name(ecm);
    model_ = entity;
    qualification_ = sdf->Get<bool>("motion_qualification", false).first;
    drive_ = node_.Advertise<gz::msgs::Twist>(prefix + "/guarded_cmd_vel");
    status_ = node_.Advertise<gz::msgs::StringMsg>(prefix + "/command_watchdog/status");
    const bool subscribed = node_.Subscribe(prefix + "/cmd_vel", &CommandWatchdog::OnCommand, this);
    const bool advertised = node_.Advertise(prefix + "/command_watchdog/estop",
                                            &CommandWatchdog::OnEmergencyStop, this);
    const bool armAdvertised = node_.Advertise(prefix + "/command_watchdog/arm_qualification",
                                               &CommandWatchdog::OnArm, this);
    const bool eventAdvertised = node_.Advertise(prefix + "/command_watchdog/stop_event",
                                                &CommandWatchdog::OnStopEvent, this);
    configured_ = subscribed && advertised && armAdvertised && eventAdvertised &&
                  drive_.Valid() && status_.Valid() &&
                  left_ != gz::sim::kNullEntity && right_ != gz::sim::kNullEntity;
    std::cerr << "watchdog_lifecycle event=configure pid=" << getpid()
              << " entity=" << model_ << " configured=" << configured_ << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
  }

  void Reset(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::cerr << "watchdog_lifecycle event=reset pid=" << getpid()
              << " entity=" << model_ << " sim_ns=" << info.simTime.count() << " wall="
              << std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
              << std::endl;
    latched_ = "reset";
    ZeroWheelTargets(ecm);
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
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
      latched_ = "expired";
    }

    const auto pose = gz::sim::worldPose(model_, ecm);
    if (armed_ && latched_.empty() &&
        (now - armed_at_ > std::chrono::seconds(2) ||
         !std::isfinite(pose.Pos().X()) || !std::isfinite(pose.Pos().Y()) ||
         !std::isfinite(pose.Rot().Yaw()) ||
         std::hypot(pose.Pos().X(), pose.Pos().Y()) > 0.09 ||
         std::abs(pose.Rot().Yaw()) > 0.12))
      latched_ = "qualification_boundary";

    const char* state = !configured_ ? "configuration_fault" :
                        !latched_.empty() ? latched_.c_str() :
                        info.paused ? "paused" :
                        !has_command_ ? "awaiting_command" :
                        !armed_ ? "zero_only" : "leased";
    const bool can_drive = configured_ && latched_.empty() && !info.paused &&
                           has_command_ && armed_;
    if (!can_drive || IsZero(command_)) ZeroWheelTargets(ecm);

    if (now - last_publish_ >= std::chrono::milliseconds(20)) {
      drive_.Publish(can_drive ? command_ : gz::msgs::Twist{});
      last_publish_ = now;
    }
    if (now - last_status_ >= std::chrono::milliseconds(20)) {
      const bool zero = WheelIsZero(ecm, left_) && WheelIsZero(ecm, right_);
      gz::msgs::StringMsg message;
      const auto sim = std::chrono::duration<double>(info.simTime).count();
      const auto wall = std::chrono::duration<double>(now.time_since_epoch()).count();
      message.set_data(std::string(state) + (zero ? " wheel_targets_zero=true" :
                                                   " wheel_targets_zero=false") +
                       " sim=" + std::to_string(sim) + " wall=" + std::to_string(wall) +
                       " x=" + std::to_string(pose.Pos().X()) +
                       " y=" + std::to_string(pose.Pos().Y()) +
                       " yaw=" + std::to_string(pose.Rot().Yaw()) +
                       " stop_event=" + (stop_event_.empty() ? "none" : stop_event_) +
                       " stop_received_wall=" + std::to_string(stop_received_wall_));
      status_.Publish(message);
      last_status_ = now;
    }
  }

private:
  using Clock = std::chrono::steady_clock;

  static bool IsZero(const gz::msgs::Twist& message)
  {
    return message.linear().x() == 0.0 && message.angular().z() == 0.0;
  }

  void OnCommand(const gz::msgs::Twist& message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latched_.empty()) return;
    const auto now = Clock::now();
    if (has_command_ && now - received_ > timeout_) {
      latched_ = "expired";
      return;
    }
    const double linear = message.linear().x();
    const double angular = message.angular().z();
    if (!(linear >= 0.0 && linear <= 0.03 &&
          (qualification_ ? std::abs(angular) <= 0.08 : angular == 0.0)) ||
        message.linear().y() != 0.0 || message.linear().z() != 0.0 ||
        message.angular().x() != 0.0 || message.angular().y() != 0.0 ||
        (!armed_ && !IsZero(message))) {
      latched_ = "invalid_command";
      return;
    }
    command_ = message;
    received_ = now;
    has_command_ = true;
  }

  bool OnArm(const gz::msgs::Boolean& request, gz::msgs::Boolean& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data() && qualification_ && configured_ && has_command_ &&
        IsZero(command_) && !armed_ && latched_.empty() && Clock::now() - received_ <= timeout_) {
      armed_at_ = Clock::now();
      armed_ = true;
      response.set_data(true);
    }
    return true;
  }

  bool OnEmergencyStop(const gz::msgs::Boolean& request, gz::msgs::Boolean& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data()) latched_ = "emergency_stop";
    response.set_data(latched_ == "emergency_stop");
    return true;
  }

  bool OnStopEvent(const gz::msgs::StringMsg& request, gz::msgs::StringMsg& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data().empty() || request.data().size() > 64) {
      response.set_data("invalid_stop_event");
      return true;
    }
    stop_event_ = request.data();
    stop_received_wall_ = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    latched_ = "emergency_stop";
    response.set_data(stop_event_);
    return true;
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
  const std::chrono::milliseconds timeout_{300};
  std::string latched_;
  std::string stop_event_;
  double stop_received_wall_{0.0};
  bool configured_{false};
  bool qualification_{false};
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
