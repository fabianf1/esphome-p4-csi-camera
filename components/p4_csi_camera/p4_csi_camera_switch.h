#pragma once

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/component.h"
#include "esphome/components/switch/switch.h"
#include "p4_csi_camera.h"

namespace esphome {
namespace p4_csi_camera {

enum SwitchMode : uint8_t {
  SWITCH_MODE_VERTICAL = 0,
  SWITCH_MODE_HORIZONTAL = 1,
  SWITCH_MODE_AE_LOCK = 2,
  SWITCH_MODE_AWB = 3,
  SWITCH_MODE_LOW_LIGHT = 4,
};

class P4CSICameraSwitch : public switch_::Switch, public Component {
 public:
  void set_camera(P4CSICamera *camera) { this->camera_ = camera; }
  void set_switch_mode(uint8_t mode) { this->switch_mode_ = (SwitchMode) mode; }

  void setup() override {
    bool state;
    switch (this->switch_mode_) {
      case SWITCH_MODE_HORIZONTAL:
        state = this->camera_->get_horizontal_flip();
        break;
      case SWITCH_MODE_AE_LOCK:
        state = this->camera_->get_ae_lock();
        break;
      case SWITCH_MODE_AWB:
        state = this->camera_->get_sw_awb();
        break;
      case SWITCH_MODE_LOW_LIGHT:
        state = this->camera_->get_low_light();
        break;
      case SWITCH_MODE_VERTICAL:
      default:
        state = this->camera_->get_vertical_flip();
        break;
    }
    this->publish_state(state);
  }

  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

 protected:
  void write_state(bool state) override {
    switch (this->switch_mode_) {
      case SWITCH_MODE_HORIZONTAL:
        this->camera_->set_horizontal_flip_runtime(state);
        break;
      case SWITCH_MODE_AE_LOCK:
        this->camera_->set_ae_lock_runtime(state);
        break;
      case SWITCH_MODE_AWB:
        this->camera_->set_sw_awb_runtime(state);
        break;
      case SWITCH_MODE_LOW_LIGHT:
        this->camera_->set_low_light_runtime(state);
        break;
      case SWITCH_MODE_VERTICAL:
      default:
        this->camera_->set_vertical_flip_runtime(state);
        break;
    }
    this->publish_state(state);
  }

  P4CSICamera *camera_{nullptr};
  SwitchMode switch_mode_{SWITCH_MODE_VERTICAL};
};

}  // namespace p4_csi_camera
}  // namespace esphome

#endif  // USE_ESP32_VARIANT_ESP32P4
