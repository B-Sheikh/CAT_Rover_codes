// Simulation-only watchdog. DiffDrive otherwise retains its last velocity.
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <chrono>
#include <mutex>
#include <cmath>

namespace cat {
class CommandWatchdog: public gz::sim::System, public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate {
  gz::transport::Node node;
  gz::transport::Node::Publisher pub;
  std::mutex mutex;
  gz::msgs::Twist latest;
  std::chrono::steady_clock::time_point received{};
 public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    pub=node.Advertise<gz::msgs::Twist>("/cat/cmd_vel");
    node.Subscribe("/cat/cmd_requested", &CommandWatchdog::OnCommand, this);
  }
  void OnCommand(const gz::msgs::Twist &message) {
    std::lock_guard<std::mutex> guard(mutex);
    if(!std::isfinite(message.linear().x()) || !std::isfinite(message.angular().z()) ||
       std::abs(message.linear().x())>0.3 || std::abs(message.angular().z())>1.5)return;
    latest=message;received=std::chrono::steady_clock::now();
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &) override {
    if(info.paused)return;
    gz::msgs::Twist command;
    {
      std::lock_guard<std::mutex> guard(mutex);
      if(std::chrono::steady_clock::now()-received<std::chrono::milliseconds(300))command=latest;
    }
    pub.Publish(command);
  }
};
}
GZ_ADD_PLUGIN(cat::CommandWatchdog,gz::sim::System,cat::CommandWatchdog::ISystemConfigure,
              cat::CommandWatchdog::ISystemPreUpdate)
