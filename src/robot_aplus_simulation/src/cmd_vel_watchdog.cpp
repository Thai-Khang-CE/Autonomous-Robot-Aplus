// Gazebo-layer cmd_vel watchdog: stops DiffDrive if velocity commands go stale.
#include <gz/msgs/twist.pb.h>

#include <chrono>
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <memory>
#include <mutex>
#include <sdf/Element.hh>
#include <string>

namespace robot_aplus
{
class CmdVelWatchdog : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity&, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager&, gz::sim::EventManager&) override
  {
    if (sdf) {
      if (sdf->HasElement("topic")) topic_ = sdf->Get<std::string>("topic");
      if (sdf->HasElement("timeout")) timeout_sec_ = sdf->Get<double>("timeout");
    }
    if (topic_.empty() || !std::isfinite(timeout_sec_) || timeout_sec_ <= 0.0) {
      gzerr << "CmdVelWatchdog: invalid topic or timeout; using defaults\n";
      topic_ = "/model/robot_aplus/cmd_vel";
      timeout_sec_ = 0.5;
    }
    timeout_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_sec_));
    // Subscribe only at startup; advertise lazily on first non-zero command so
    // observation-only runs keep zero publishers on the actuator topic.
    node_.Subscribe(topic_, &CmdVelWatchdog::OnCmdVel, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager&) override
  {
    if (info.paused) return;
    bool should_advertise = false;
    bool should_stop = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stamp_pending_) {
        last_cmd_time_ = info.simTime;
        stamp_pending_ = false;
      }
      if (active_ && !advertised_) {
        should_advertise = true;
        advertised_ = true;
      }
      if (active_ && (info.simTime - last_cmd_time_) >= timeout_) {
        should_stop = true;
        active_ = false;
      }
    }
    if (should_advertise) {
      pub_ = node_.Advertise<gz::msgs::Twist>(topic_);
    }
    if (should_stop && pub_.Valid()) {
      gz::msgs::Twist zero;
      pub_.Publish(zero);
      gzwarn << "CmdVelWatchdog: cmd_vel timeout (" << timeout_sec_ << " s), commanding stop on "
             << topic_ << "\n";
    }
  }

private:
  void OnCmdVel(const gz::msgs::Twist& msg)
  {
    const double lin_x = msg.linear().x();
    const double lin_y = msg.linear().y();
    const double ang_z = msg.angular().z();
    const bool non_zero = std::abs(lin_x) > kEps || std::abs(lin_y) > kEps ||
                          std::abs(ang_z) > kEps || !std::isfinite(lin_x) ||
                          !std::isfinite(lin_y) || !std::isfinite(ang_z);
    std::lock_guard<std::mutex> lock(mutex_);
    if (non_zero) {
      active_ = true;
      stamp_pending_ = true;
    } else {
      active_ = false;
      stamp_pending_ = false;
    }
  }

  static constexpr double kEps = 1e-6;

  std::string topic_{"/model/robot_aplus/cmd_vel"};
  double timeout_sec_{0.5};
  std::chrono::steady_clock::duration timeout_{std::chrono::milliseconds(500)};
  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
  std::mutex mutex_;
  bool advertised_{false};
  bool active_{false};
  bool stamp_pending_{false};
  std::chrono::steady_clock::duration last_cmd_time_{0};
};
}  // namespace robot_aplus

GZ_ADD_PLUGIN(robot_aplus::CmdVelWatchdog, gz::sim::System,
              robot_aplus::CmdVelWatchdog::ISystemConfigure,
              robot_aplus::CmdVelWatchdog::ISystemPreUpdate)
