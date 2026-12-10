// Copyright 2026 The WheelOS Authors.

#include <cstdint>
#include <cstdlib>
#include <memory>

#include "wheelos_msgs/sensor_msgs/sensor_image.pb.h"

#include "cyber/component/component.h"
#include "cyber/component/timer_component.h"

class SyntheticSensor final : public apollo::cyber::TimerComponent {
 public:
  bool Init() override {
    const char* topic = std::getenv("SYSTEM_TEST_SENSOR_TOPIC");
    if (topic == nullptr || *topic == '\0') {
      return false;
    }
    writer_ = node_->CreateWriter<apollo::drivers::Image>(topic);
    return writer_ != nullptr;
  }

  bool Proc() override {
    auto image = std::make_shared<apollo::drivers::Image>();
    image->mutable_header()->set_sequence_num(sequence_++);
    image->set_frame_id("synthetic");
    image->set_height(1);
    image->set_width(2);
    image->set_step(2);
    image->set_encoding("mono8");
    image->set_data("AB");
    return writer_->Write(image);
  }

  void Clear() override {
    apollo::cyber::TimerComponent::Clear();
    AINFO << "Cleanup synthetic sensor";
  }

 private:
  uint32_t sequence_ = 0;
  std::shared_ptr<apollo::cyber::Writer<apollo::drivers::Image>> writer_;
};

CYBER_REGISTER_COMPONENT(SyntheticSensor)
