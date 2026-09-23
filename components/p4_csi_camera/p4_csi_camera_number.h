#pragma once

#ifdef USE_ESP32_VARIANT_ESP32P4

#include <cmath>

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/components/number/number.h"
#include "p4_csi_camera.h"

namespace esphome {
namespace p4_csi_camera {

enum CameraNumberType : uint8_t {
  NUM_JPEG_QUALITY = 0,
  NUM_WB_RED = 1,
  NUM_WB_GREEN = 2,
  NUM_WB_BLUE = 3,
  NUM_AE_TARGET = 4,
  NUM_MAX_FRAMERATE = 5,
};

class P4CSICameraNumber : public number::Number, public Component {
 public:
  void set_camera(P4CSICamera *camera) { this->camera_ = camera; }
  void set_number_type(uint8_t type) { this->type_ = (CameraNumberType) type; }

  void setup() override {
    float val;
    switch (this->type_) {
      case NUM_WB_RED:
        val = this->camera_->get_sw_wb_r();
        break;
      case NUM_WB_GREEN:
        val = this->camera_->get_sw_wb_g();
        break;
      case NUM_WB_BLUE:
        val = this->camera_->get_sw_wb_b();
        break;
      case NUM_AE_TARGET:
        val = (float) this->camera_->get_ae_target();
        break;
      case NUM_MAX_FRAMERATE:
        val = this->camera_->get_max_framerate();
        break;
      case NUM_JPEG_QUALITY:
      default:
        val = (float) this->camera_->get_jpeg_quality();
        break;
    }
    this->publish_state(val);
  }

  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

  // The WB gains are the output of the gray-world AWB loop and drift over
  // time, so HA should mirror the live values. The other numbers only change
  // through this entity and don't need polling.
  void loop() override {
    float val;
    switch (this->type_) {
      case NUM_WB_RED:
        val = this->camera_->get_sw_wb_r();
        break;
      case NUM_WB_GREEN:
        val = this->camera_->get_sw_wb_g();
        break;
      case NUM_WB_BLUE:
        val = this->camera_->get_sw_wb_b();
        break;
      default:
        return;
    }

    uint32_t now = millis();
    if (now - this->last_publish_ms_ < 5000) {
      return;
    }
    this->last_publish_ms_ = now;

    // Republish only on real drift so HA isn't spammed by no-op updates.
    if (this->has_state() && fabsf(val - this->state) < 0.005f) {
      return;
    }
    this->publish_state(val);
  }

 protected:
  void control(float value) override {
    this->publish_state(value);
    switch (this->type_) {
      case NUM_WB_RED:
        this->camera_->set_sw_wb_r(value);
        break;
      case NUM_WB_GREEN:
        this->camera_->set_sw_wb_g(value);
        break;
      case NUM_WB_BLUE:
        this->camera_->set_sw_wb_b(value);
        break;
      case NUM_AE_TARGET:
        this->camera_->set_ae_target_runtime((int) value);
        break;
      case NUM_MAX_FRAMERATE:
        this->camera_->set_max_framerate_runtime(value);
        break;
      case NUM_JPEG_QUALITY:
      default:
        this->camera_->set_jpeg_quality_runtime((uint8_t) value);
        break;
    }
  }

  P4CSICamera *camera_{nullptr};
  CameraNumberType type_{NUM_JPEG_QUALITY};
  uint32_t last_publish_ms_{0};
};

}  // namespace p4_csi_camera
}  // namespace esphome

#endif  // USE_ESP32_VARIANT_ESP32P4
