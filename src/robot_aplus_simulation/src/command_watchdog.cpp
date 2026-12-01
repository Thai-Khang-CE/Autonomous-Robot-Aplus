// Simulator-side command lease and independent emergency stop.
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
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
  // DiffDrive uses priority 0. Override its wheel targets in the same PreUpdate phase.
  PriorityType ConfigurePriority() override { return 10; }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
  {
    const gz::sim::Model model(entity);
    left_ = model.JointByName(ecm, "left_wheel_joint");
    right_ = model.JointByName(ecm, "right_wheel_joint");
    const std::string prefix = "/model/" + model.Name(ecm);
    allow_motion_ = sdf->Get<bool>("allow_motion", false).first;
    drive_ = node_.Advertise<gz::msgs::Twist>(prefix + "/guarded_cmd_vel");
    status_ = node_.Advertise<gz::msgs::StringMsg>(prefix + "/command_watchdog/status");
    const bool subscribed = node_.Subscribe(prefix + "/cmd_vel", &CommandWatchdog::OnCommand, this);
    const bool advertised = node_.Advertise(prefix + "/command_watchdog/estop",
                                            &CommandWatchdog::OnEmergencyStop, this);
    configured_ = subscribed && advertised && drive_.Valid() && status_.Valid() &&
                  left_ != gz::sim::kNullEntity && right_ != gz::sim::kNullEntity;
  }

  void Reset(const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latched_ = "reset";
    ZeroWheelTargets(ecm);
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (info.paused && has_command_ && ever_running_ && latched_.empty()) latched_ = "paused";
    if (has_command_ && ever_running_ && now - last_step_ > timeout_ && latched_.empty())
      latched_ = "simulator_stalled";
    last_step_ = now;
    ever_running_ = ever_running_ || !info.paused;
    if (has_command_ && now - received_ > timeout_ && latched_.empty()) latched_ = "expired";

    const char* state = !configured_ ? "configuration_fault" :
                        !latched_.empty() ? latched_.c_str() :
                        info.paused ? "paused" :
                        !has_command_ ? "awaiting_command" :
                        !allow_motion_ ? "zero_only" : "leased";
    const bool can_drive = configured_ && latched_.empty() && !info.paused &&
                           has_command_ && allow_motion_;
    if (!can_drive || IsZero(command_)) ZeroWheelTargets(ecm);

    if (now - last_publish_ >= std::chrono::milliseconds(20)) {
      drive_.Publish(can_drive ? command_ : gz::msgs::Twist{});
      last_publish_ = now;
    }
    if (now - last_status_ >= std::chrono::milliseconds(100)) {
      const bool zero = WheelIsZero(ecm, left_) && WheelIsZero(ecm, right_);
      gz::msgs::StringMsg message;
      message.set_data(std::string(state) + (zero ? " wheel_targets_zero=true" :
                                                   " wheel_targets_zero=false"));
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
    if (!(linear >= 0.0 && linear <= 0.25 && std::abs(angular) <= 0.7) ||
        message.linear().y() != 0.0 || message.linear().z() != 0.0 ||
        message.angular().x() != 0.0 || message.angular().y() != 0.0 ||
        (!allow_motion_ && !IsZero(message))) {
      latched_ = "invalid_command";
      return;
    }
    command_ = message;
    received_ = now;
    has_command_ = true;
  }

  bool OnEmergencyStop(const gz::msgs::Boolean& request, gz::msgs::Boolean& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data()) latched_ = "emergency_stop";
    response.set_data(latched_ == "emergency_stop");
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

  gz::sim::Entity left_{gz::sim::kNullEntity};
  gz::sim::Entity right_{gz::sim::kNullEntity};
  std::mutex mutex_;
  gz::msgs::Twist command_;
  Clock::time_point received_{};
  Clock::time_point last_step_{};
  Clock::time_point last_publish_{};
  Clock::time_point last_status_{};
  const std::chrono::milliseconds timeout_{300};
  std::string latched_;
  bool configured_{false};
  bool allow_motion_{false};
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
