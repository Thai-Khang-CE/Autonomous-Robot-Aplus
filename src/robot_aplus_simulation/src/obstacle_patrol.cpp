// Bounded force-driven prismatic obstacle, synchronized to simulation time.
#include <gz/msgs/contacts.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/transport/Node.hh>
#include <memory>
#include <mutex>
#include <sdf/Element.hh>
#include <string>

namespace robot_aplus
{
class ObstaclePatrol : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
  {
    joint_ = gz::sim::Model(entity).JointByName(ecm, "slide");
    if (!sdf || !sdf->HasElement("amplitude") || !sdf->HasElement("period")) {
      joint_ = gz::sim::kNullEntity;
      gzerr << "ObstaclePatrol: missing amplitude or period SDF element\n";
      return;
    }
    amplitude_ = sdf->Get<double>("amplitude");
    period_ = sdf->Get<double>("period");
    if (joint_ == gz::sim::kNullEntity || !std::isfinite(amplitude_) || !std::isfinite(period_) ||
        amplitude_ <= 0 || period_ <= 0) {
      joint_ = gz::sim::kNullEntity;
      gzerr << "ObstaclePatrol: invalid slide joint or trajectory\n";
      return;
    }
    if (sdf->HasElement("contact_topic")) {
      const auto topic = sdf->Get<std::string>("contact_topic");
      if (!topic.empty()) {
        node_.Subscribe(topic, &ObstaclePatrol::OnContacts, this);
      }
    }
    if (!ecm.EntityHasComponentType(joint_, gz::sim::components::JointPosition::typeId)) {
      ecm.CreateComponent(joint_, gz::sim::components::JointPosition());
    }
    if (!ecm.EntityHasComponentType(joint_, gz::sim::components::JointVelocity::typeId)) {
      ecm.CreateComponent(joint_, gz::sim::components::JointVelocity());
    }
    if (!ecm.EntityHasComponentType(joint_, gz::sim::components::JointForceCmd::typeId)) {
      ecm.CreateComponent(joint_, gz::sim::components::JointForceCmd({0.0}));
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    if (info.paused || joint_ == gz::sim::kNullEntity) return;
    auto* position = ecm.Component<gz::sim::components::JointPosition>(joint_);
    auto* velocity = ecm.Component<gz::sim::components::JointVelocity>(joint_);
    auto* force = ecm.Component<gz::sim::components::JointForceCmd>(joint_);
    if (!position || !velocity || !force || position->Data().empty() || velocity->Data().empty() ||
        force->Data().empty()) {
      return;
    }

    bool in_contact = false;
    {
      std::lock_guard<std::mutex> lock(contact_mutex_);
      if (contact_pending_) {
        last_contact_time_ = info.simTime;
        has_contact_ = true;
        contact_pending_ = false;
      }
      if (has_contact_ && (info.simTime - last_contact_time_) < kContactYieldDuration) {
        in_contact = true;
      }
    }

    if (in_contact) {
      // Yield on contact: apply gentle damping only so the obstacle never shoves or tips the robot.
      const double damp = -kVelocityGain * velocity->Data()[0];
      force->Data()[0] = std::clamp(damp, -kMaxForce, kMaxForce);
      return;
    }

    const double t = std::chrono::duration<double>(info.simTime).count();
    const double frequency = 2.0 * std::acos(-1.0) / period_;
    const double target = amplitude_ * std::sin(frequency * t);
    const double target_velocity = amplitude_ * frequency * std::cos(frequency * t);
    // Low bounded force ensures contact resists motion without tipping the 1.75 kg robot.
    const double command = kPositionGain * (target - position->Data()[0]) +
                           kVelocityGain * (target_velocity - velocity->Data()[0]);
    force->Data()[0] = std::clamp(command, -kMaxForce, kMaxForce);
  }

private:
  void OnContacts(const gz::msgs::Contacts& msg)
  {
    if (msg.contact_size() > 0) {
      std::lock_guard<std::mutex> lock(contact_mutex_);
      contact_pending_ = true;
    }
  }

  static constexpr double kPositionGain = 40.0;
  static constexpr double kVelocityGain = 12.0;
  // Peak inertial force is <0.07 N; 4.0 N gives ample tracking headroom while keeping
  // lateral tipping torque (0.68 N*m) far below the robot's 2.49 N*m roll restoring torque.
  static constexpr double kMaxForce = 4.0;
  static constexpr auto kContactYieldDuration = std::chrono::milliseconds(200);

  gz::sim::Entity joint_{gz::sim::kNullEntity};
  double amplitude_{1.0};
  double period_{32.0};
  gz::transport::Node node_;
  std::mutex contact_mutex_;
  bool contact_pending_{false};
  bool has_contact_{false};
  std::chrono::steady_clock::duration last_contact_time_{0};
};
}  // namespace robot_aplus

GZ_ADD_PLUGIN(robot_aplus::ObstaclePatrol, gz::sim::System,
              robot_aplus::ObstaclePatrol::ISystemConfigure,
              robot_aplus::ObstaclePatrol::ISystemPreUpdate)
