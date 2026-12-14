#include <atomic>
#include <iostream>
#include <memory>

#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace robot_aplus
{
/// Stop the qualification fixture from the simulator update thread. The
/// Transport callback only queues a request and never runs Gazebo stop events.
class FixtureShutdown : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &,
                 const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &events) override
  {
    this->events_ = &events;
    if (!this->node_.Advertise("/robot_aplus/qualification/shutdown",
                              &FixtureShutdown::Request, this))
    {
      std::cerr << "fixture_shutdown failed to advertise" << std::endl;
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &,
                 gz::sim::EntityComponentManager &) override
  {
    if (this->pending_.exchange(false))
    {
      std::cerr << "fixture_shutdown stop on update thread" << std::endl;
      this->events_->Emit<gz::sim::events::Stop>();
    }
  }

private:
  bool Request(const gz::msgs::Boolean &request, gz::msgs::Boolean &response)
  {
    if (request.data() && !this->requested_.exchange(true))
    {
      this->pending_.store(true);
    }
    response.set_data(this->requested_.load());
    return true;
  }

  gz::sim::EventManager *events_{nullptr};
  std::atomic<bool> requested_{false};
  std::atomic<bool> pending_{false};
  gz::transport::Node node_;
};
}

GZ_ADD_PLUGIN(robot_aplus::FixtureShutdown, gz::sim::System,
              robot_aplus::FixtureShutdown::ISystemConfigure,
              robot_aplus::FixtureShutdown::ISystemPreUpdate)
