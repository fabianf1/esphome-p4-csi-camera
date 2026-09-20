#pragma once

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/components/camera/camera.h"
#include "esphome/core/helpers.h"

#include <vector>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "driver/jpeg_encode.h"

namespace esphome {
namespace p4_csi_camera {

using namespace esphome::camera;

class P4CSICamera;

// CameraImage implementation. Owns its bytes via a lease on the JPEG slot
// the frame was encoded into: while any reader still consumes the image the
// slot cannot be reused, so a faster-following frame can never overwrite
// data mid-transmission (the old single shared output buffer produced torn
// images whenever a client was slower than the frame rate).
class P4CSICameraImage : public camera::CameraImage {
 public:
  P4CSICameraImage(uint8_t *data, size_t length, uint8_t requesters,
                   std::shared_ptr<uint8_t> lease)
      : data_(data), length_(length), requesters_(requesters), lease_(std::move(lease)) {}
  uint8_t *get_data_buffer() override { return this->data_; }
  size_t get_data_length() override { return this->length_; }
  bool was_requested_by(camera::CameraRequester requester) const override {
    return this->requesters_ & (1 << (uint8_t)requester);
  }
 protected:
  uint8_t *data_;
  size_t length_;
  uint8_t requesters_;
  std::shared_ptr<uint8_t> lease_;
};

// CameraImageReader implementation
class P4CSICameraImageReader : public camera::CameraImageReader {
 public:
  P4CSICameraImageReader() {}
  ~P4CSICameraImageReader() {}
  void set_image(std::shared_ptr<camera::CameraImage> image) override;
  size_t available() const override;
  uint8_t *peek_data_buffer() override;
  void consume_data(size_t consumed) override;
  void return_image() override;
 protected:
  std::shared_ptr<P4CSICameraImage> image_;
  size_t offset_{0};
};

// Main Camera Component
class P4CSICamera : public camera::Camera {
 public:
  P4CSICamera();

  void set_data_lanes(uint8_t lanes) { this->data_lanes_ = lanes; }
  void set_max_update_interval(uint32_t interval) { this->max_update_interval_ = interval; }
  void set_idle_update_interval(uint32_t interval) { this->idle_update_interval_ = interval; }
  void set_reset_pin(int8_t pin) { this->reset_pin_ = pin; }
  void set_power_pin(int8_t pin) { this->power_pin_ = pin; }
  void set_jpeg_quality(uint8_t quality) { this->jpeg_quality_ = quality; }
  void set_vertical_flip(bool flip) { this->vertical_flip_ = flip; }
  void set_horizontal_flip(bool flip) { this->horizontal_flip_ = flip; }

  // ISP gamma curve exponent. Lower = brighter/less contrasty.
  // 1.0 disables the correction (raw linear response).
  void set_gamma(float gamma) { this->isp_gamma_ = gamma; }
  // ISP colour-module brightness. 0 is neutral; positive brightens.
  void set_isp_brightness(int brightness) { this->isp_brightness_ = brightness; }

  // Software tone mapping applied to every frame (see p4_csi_camera.cpp).
  // The esp_ipa pipeline drives the ISP gamma/contrast, so these stay neutral
  // (1.0/1.0/0) unless you deliberately want a software curve on top.
  // sw_gamma < 1.0 lifts the midtones; 1.0 is a straight line. sw_gain scales
  // the whole range, sw_black adds a flat lift.
  void set_sw_gamma(float gamma) {
    this->sw_gamma_ = gamma;
    this->lut_ready_ = false;
  }
  void set_sw_gain(float gain) {
    this->sw_gain_ = gain;
    this->lut_ready_ = false;
  }
  void set_sw_black(int black) {
    this->sw_black_ = black;
    this->lut_ready_ = false;
  }

  // Software white-balance gains applied per frame, 1.0 is neutral. The
  // hardware WB module (WBG) needs an ECO5 chip, so on this board colour is
  // corrected here. With sw_awb enabled these are only the starting point:
  // the gray-world loop then retunes them every frame.
  void set_sw_wb_r(float gain) { this->sw_wb_r_ = gain; }
  void set_sw_wb_g(float gain) { this->sw_wb_g_ = gain; }
  void set_sw_wb_b(float gain) { this->sw_wb_b_ = gain; }
  // Gray-world software auto white balance (see loop()). Boot-time value;
  // use the "Camera Auto White Balance" switch to toggle at runtime.
  void set_sw_awb(bool awb) { this->sw_awb_ = awb; }
  // Boot-time AGC lock. Locked = exposure frozen (software gain hold + the
  // sensor-side AGC off); unlocked = the software AE loop follows the AE
  // target number.
  void set_ae_lock(bool lock) { this->ae_lock_ = lock; }

  // Runtime setters (apply immediately via V4L2 if initialized)
  void set_jpeg_quality_runtime(uint8_t quality);
  void set_vertical_flip_runtime(bool flip);
  void set_horizontal_flip_runtime(bool flip);
  // Manual AE. Brightness control is software: with the lock off, loop()
  // trims the software gain until the mean luma matches the AE target
  // number. The lock freezes that loop and also stops the esp_ipa AGC from
  // rewriting the sensor AE-target register (V4L2_CID_EXPOSURE) - a write
  // path that has no visible effect on this board, kept for best effort.
  void set_ae_lock_runtime(bool lock);
  void set_ae_target_runtime(int target);
  // Runtime AWB toggle (switch entity). Restarting the loop is seamless: the
  // gray-world engine always warm-starts from the current sw_wb_* gains.
  void set_sw_awb_runtime(bool awb);

  uint8_t get_jpeg_quality() const { return this->jpeg_quality_; }
  bool get_vertical_flip() const { return this->vertical_flip_; }
  bool get_horizontal_flip() const { return this->horizontal_flip_; }
  float get_sw_wb_r() const { return this->sw_wb_r_; }
  float get_sw_wb_g() const { return this->sw_wb_g_; }
  float get_sw_wb_b() const { return this->sw_wb_b_; }
  bool get_sw_awb() const { return this->sw_awb_; }
  bool get_ae_lock() const { return this->ae_lock_; }
  int get_ae_target() const { return this->ae_target_; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void start_stream(camera::CameraRequester requester) override;
  void stop_stream(camera::CameraRequester requester) override;
  void request_image(camera::CameraRequester requester) override;
  void add_listener(camera::CameraListener *listener) override;
  void add_image_callback(std::function<void(std::shared_ptr<camera::CameraImage>)> &&callback);
  camera::CameraImageReader *create_image_reader() override;

 protected:
  bool has_requested_image_() const;

  // Configuration
  uint8_t data_lanes_{2};
  int8_t reset_pin_{-1};
  int8_t power_pin_{-1};
  uint32_t max_update_interval_{500};
  uint32_t idle_update_interval_{10000};
  uint8_t jpeg_quality_{40};
  bool vertical_flip_{false};
  bool horizontal_flip_{false};

  // V4L2 video device
  int video_fd_{-1};
  uint8_t *frame_buffers_[6]{};
  size_t frame_buf_size_{0};
  uint16_t frame_width_{0};
  uint16_t frame_height_{0};

  // ISP (separate V4L2 M2M node). The esp_ipa pipeline (built from the fork's
  // ov02c10_default.json) drives AWB/AEC/AGC/gamma/CCM per frame, so the
  // manual controls below are only used when explicitly configured.
  int isp_fd_{-1};
  float isp_gamma_{0.45f};
  bool isp_brightness_set_{false};
  int isp_brightness_{30};

  void apply_isp_gamma_();
  void apply_isp_brightness_();

  // Software tone mapping. A 256-entry LUT is built whenever a parameter
  // changes and applied per pixel in loop(). Deterministic, unlike the ISP.
  float sw_gamma_{0.55f};
  float sw_gain_{1.0f};
  int sw_black_{0};
  // Software white-balance gains (1.0 = neutral). With sw_awb_ the gray-world
  // loop in loop() rewrites these every frame; the WB number entities mirror
  // them to HA.
  float sw_wb_r_{1.0f};
  float sw_wb_g_{1.0f};
  float sw_wb_b_{1.0f};
  bool sw_awb_{false};
  // Boot-time AGC lock. Unlocked (default): the software AE loop in loop()
  // enforces the AE target number by trimming the software gain. Locked:
  // exposure is frozen (software gain hold + sensor-side AGC disabled).
  bool ae_lock_{false};
  // AE aim as mean luma of the final image (2-200; 100 is a neutral default).
  // Written to the sensor AE-target register (clamped to its 2-128 range) on
  // a best-effort basis and enforced in software while unlocked.
  int ae_target_{100};
  uint8_t lut_[256]{};
  bool lut_ready_{false};
  uint32_t frame_count_{0};

  void build_lut_();
  inline uint8_t apply_lut_(uint8_t value) const { return this->lut_[value]; }
  // Single-channel gray-world AWB update (see loop()).
  void awb_step_(float target, float *gain);

  // JPEG encoder. Output uses rotating slots: encode into a slot whose
  // lease is no longer held by any reader, and hand the lease to the
  // published image. If all slots are still owned by slow readers, the new
  // frame is dropped instead of corrupting a live one.
  jpeg_encoder_handle_t jpeg_handle_{nullptr};
  static constexpr int NUM_JPEG_SLOTS = 3;
  // 1.5 MB per slot comfortably covers worst-case q40 JPEG for 1928x1092
  // (typical frames are 100-400 KB); the encoder validates capacity.
  static constexpr size_t JPEG_SLOT_HINT = 1536 * 1024;
  struct JpegSlot {
    uint8_t *data{nullptr};
    size_t cap{0};
    // use_count() == 1 means only the slot itself holds it (free to encode);
    // a published image adds a reference until its last reader is done.
    std::shared_ptr<uint8_t> lease{};
  };
  JpegSlot jpeg_slots_[NUM_JPEG_SLOTS]{};
  int jpeg_slot_next_{0};
  JpegSlot *acquire_jpeg_slot_();

  // State
  bool initialized_{false};
  std::shared_ptr<P4CSICameraImage> current_image_;
  uint8_t single_requesters_{0};
  uint8_t stream_requesters_{0};
  uint64_t last_update_{0};

  // Callbacks
  CallbackManager<void(std::shared_ptr<camera::CameraImage>)> new_image_callback_{};
  std::vector<camera::CameraListener *> listeners_;
};

extern P4CSICamera *global_p4_csi_camera;

}  // namespace p4_csi_camera
}  // namespace esphome

// Include platform headers so codegen can find the classes
#include "p4_csi_camera_number.h"
#include "p4_csi_camera_switch.h"

#endif  // USE_ESP32_VARIANT_ESP32P4
