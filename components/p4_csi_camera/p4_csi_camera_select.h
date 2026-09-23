#pragma once

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/component.h"
#include "esphome/components/select/select.h"
#include "p4_csi_camera.h"

namespace esphome {
namespace p4_csi_camera {

// Resolution scale select: 100% / 75% / 50% / 25%. The index order must
// match SCALE_OPTIONS in select/__init__.py.
class P4CSICameraSelect : public select::Select, public Component {
 public:
  void set_camera(P4CSICamera *camera) { this->camera_ = camera; }

  void setup() override {
    switch (this->camera_->get_scale_num()) {
      case 12:
        this->publish_state("75%");
        break;
      case 8:
        this->publish_state("50%");
        break;
      case 4:
        this->publish_state("25%");
        break;
      default:
        this->publish_state("100%");
        break;
    }
  }

  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

 protected:
  void control(size_t index) override {
    static const uint8_t SCALE_NUMS[4] = {16, 12, 8, 4};
    if (index >= 4 || this->camera_ == nullptr) {
      return;
    }
    // Refuse reduced sizes when the PPA couldn't be set up: snap the entity
    // back to 100% rather than silently showing a value that does nothing.
    if (index != 0 && !this->camera_->is_ppa_ready()) {
      this->publish_state("100%");
      return;
    }
    this->camera_->set_scale_runtime(SCALE_NUMS[index]);
    this->publish_state(this->option_at(index));
    // Applied at the next frame boundary (the pipeline snapshots the scale
    // in its requesters critical section).
  }

  P4CSICamera *camera_{nullptr};
};

}  // namespace p4_csi_camera
}  // namespace esphome

#endif  // USE_ESP32_VARIANT_ESP32P4
