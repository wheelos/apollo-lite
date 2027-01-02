#include <memory>

#include "cyber/component/component.h"
#include "cyber/component/timer_component.h"
#include "wheelos_msgs/chassis_msgs/chassis.pb.h"

class HelloModule : public apollo::cyber::TimerComponent {
 public:
  bool Init() override {
    writer_ = node_->CreateWriter<apollo::canbus::Chassis>(
        "/hello_module/heartbeat");
    return writer_ != nullptr;
  }

  bool Proc() override {
    auto msg = std::make_shared<apollo::canbus::Chassis>();
    msg->set_speed_mps(0.0F);
    return writer_->Write(msg);
  }

 private:
  std::shared_ptr<apollo::cyber::Writer<apollo::canbus::Chassis>> writer_;
};

CYBER_REGISTER_COMPONENT(HelloModule)
