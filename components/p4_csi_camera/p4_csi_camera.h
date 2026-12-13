#pragma once

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/components/camera/camera.h"
#include "esphome/core/helpers.h"

#include <vector>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "driver/jpeg_encode.h"
#include "driver/ppa.h"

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

  // Software tone mapping applied per frame (see p4_csi_camera.cpp).
  // The esp_ipa pipeline drives the ISP gamma/contrast, so these stay neutral
  // (1.0/1.0/0) unless you deliberately want a software curve on top.
  // sw_gamma < 1.0 lifts the midtones; 1.0 is a straight line. sw_gain scales
  // the whole range, sw_black adds a flat lift. While AE is unlocked the
  // software AE loop retunes sw_gain toward the AE target.
  void set_sw_gamma(float gamma) { this->sw_gamma_ = gamma; }
  void set_sw_gain(float gain) { this->sw_gain_ = gain; }
  void set_sw_black(int black) { this->sw_black_ = black; }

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
  // Set when an esp_ldo channel in YAML powers the MIPI PHY (required when
  // a mipi_dsi display shares the chip): esp_video would otherwise acquire
  // LDO channel 3 itself and fail because the YAML component already owns
  // it. The YAML channel powers both DSI and CSI.
  void set_dont_init_ldo(bool dont_init) { this->dont_init_ldo_ = dont_init; }
  // Resolution scale: 16 = 100%, 12 = 75%, 8 = 50%, 4 = 25% (numerator of
  // the PPA 1/16-step scale). set_scale() takes the YAML boot default as a
  // float; the select entity switches it at runtime via set_scale_runtime().
  void set_scale(float scale);
  void set_scale_runtime(uint8_t scale_num) {
    // 16/12/8/4 only (see the select platform); guard anyway.
    this->scale_num_ = (scale_num == 16 || scale_num == 12 || scale_num == 8 || scale_num == 4)
                           ? scale_num : 16;
  }
  uint8_t get_scale_num() const { return this->scale_num_; }
  bool is_ppa_ready() const { return this->ppa_ready_; }
  // Max framerate in fps (0.5-10). Runtime-switchable; sets the pacing
  // interval (1000/fps ms).
  void set_max_framerate_runtime(float fps);
  float get_max_framerate() const {
    return this->max_update_interval_ == 0 ? 0.0f : 1000.0f / (float) this->max_update_interval_;
  }
  // Boot-time AGC lock. Locked = exposure frozen (the AE loop stops
  // adjusting); unlocked = the software AE loop follows the AE target
  // number. The esp_ipa AGC is permanently disabled either way (its old
  // "never issues writes" verdict predates the log-visibility fix and is
  // unproven either way; disabled keeps a single owner of the registers).
  void set_ae_lock(bool lock) { this->ae_lock_ = lock; }

  // Boot-time low-light mode (see set_low_light_runtime). The multiplier is
  // fixed at compile time; the switch entity only toggles the mode.
  void set_low_light(bool low_light) { this->low_light_ = low_light; }
  void set_low_light_vts_mult(int mult) { this->low_light_vts_mult_ = mult; }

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
  // Low-light mode: multiplies the sensor frame length (VTS, 0x380e/f) so
  // the AE can use a longer exposure instead of analog + digital gain -
  // cleaner shadow detail at the cost of sensor fps (and motion blur).
  // The processing pipeline (~300 ms per frame at full resolution) cannot
  // consume more than ~3 fps anyway, so the sensor running slower is
  // invisible in practice. Re-queries the sensor exposure range after the
  // switch so the AE knows the new ceiling.
  void set_low_light_runtime(bool low_light);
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
  // Live pipeline state, readable from lambdas (e.g. LVGL test UI).
  float get_sw_gain() const { return this->sw_gain_; }
  uint32_t get_frame_count() const { return this->frame_count_; }
  bool get_ae_lock() const { return this->ae_lock_; }
  bool get_low_light() const { return this->low_light_; }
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

  // Software tone mapping + white balance, fused into three tiny per-channel
  // LUTs (indexed by the raw 5/6-bit RGB565 component values) and applied in
  // one pass in the pipeline task. Deterministic, unlike the ISP.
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
  // See set_dont_init_ldo. Default false: esp_video powers the MIPI PHY
  // itself, which is correct when no YAML esp_ldo channel exists.
  bool dont_init_ldo_{false};
  // Boot-time AGC lock. Unlocked (default): the software AE loop in loop()
  // enforces the AE target number. Locked: exposure is frozen (software
  // gain hold + sensor-side AGC disabled).
  bool ae_lock_{false};
  // Low-light mode (see set_low_light_runtime). Boot state + the VTS
  // multiplier used when it is enabled.
  bool low_light_{false};
  int low_light_vts_mult_{4};
  // Two-stage software AE. Stage 1 writes the sensor's real exposure
  // (0x3501/0x3502, lines) and analog-gain menu (0x3508) via V4L2 - PROVEN
  // LIVE on this part (2026-09-30: closed-loop convergence, clean
  // readbacks, rev 0x43 as in mainline Linux). Stage 2 (digital gain)
  // covers the residual past the sensor's ceiling. The ranges below are
  // queried from the driver; query_ae_ranges_() re-queries them after a
  // low-light VTS change (the exposure ceiling follows the frame length).
  bool ae_regs_ok_{false};
  int32_t ae_exp_min_{8};
  int32_t ae_exp_max_{1156};   // VTS 1164 - 8 margin (2-lane 1080p @30fps)
  int32_t ae_gain_max_idx_{232};  // menu index; multiplier (16 + idx)/16
  int ae_exp_lines_{1132};     // current sensor state = init values
  int ae_gain_idx_{112};       // 0x80 user value = 8.0x
  float ae_gain_mult_{8.0f};
  // AE aim as mean luma of the final image (2-200; 100 is a neutral default).
  // Written to the sensor AE-target register (clamped to its 2-128 range) on
  // a best-effort basis and enforced in software while unlocked.
  int ae_target_{100};
  // Fused per-channel LUTs: index = raw RGB565 component, entry = final
  // 5/6-bit output after WB gain + tone curve. Rebuilt every frame by the
  // pipeline task (128 entries, negligible) so runtime WB/AE changes and
  // YAML values apply without any dirty-flag bookkeeping.
  uint8_t lut_r_[32]{};
  uint8_t lut_g_[64]{};
  uint8_t lut_b_[32]{};
  uint32_t frame_count_{0};

  void build_channel_luts_();
  // Single-channel gray-world AWB update (see loop()).
  void awb_step_(float target, float *gain);

  // Query the sensor's exposure/gain control ranges over V4L2 and store
  // them in ae_exp_min_/ae_exp_max_/ae_gain_max_idx_ (+ ae_regs_ok_). Runs
  // once in setup() and again whenever the low-light switch changes the
  // sensor's frame length (the exposure ceiling follows VTS).
  void query_ae_ranges_();
  // Program the sensor frame length (VTS in lines) via V4L2. Returns true
  // when the write succeeded. table 1164 lines; see set_low_light_runtime.
  bool set_sensor_vts_(int vts);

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

  // The whole frame pipeline (dequeue -> WB/tone -> flips -> JPEG encode)
  // runs in this dedicated task, NOT in loop(): loopTask is where LVGL
  // renders (LvglComponent::loop calls lv_timer_handler), and a frame's
  // ~100+ ms of work there stalled the display whenever the camera streamed.
  // Pinned to core 0 (loopTask owns core 1) at priority 2 - above the idle
  // loop, below the network tasks.
  //
  // Publishing deliberately does NOT happen in this task: the API connection
  // writes its CameraImageReader from the image callback (set_camera_state)
  // and reads it back from loop() - both must stay on loopTask or the reader
  // tears (observed as a LoadProhibited panic at a garbage address). The
  // task only hands finished frames to publish_queue_; loop() publishes.
  //
  // PublishItem must stay POD: xQueueSend/xQueueReceive copy items with
  // memcpy, which would corrupt a std::shared_ptr's refcount (the slot then
  // reads as permanently in-flight and its control block gets freed while
  // still referenced - seen as "All JPEG slots in flight" forever). loop()
  // takes the real shared_ptr lease copy from the slot on its own task.
  struct PublishItem {
    uint8_t *data;
    size_t length;
    uint8_t requesters;
    int slot_index;
  };
  static void pipeline_task_trampoline_(void *self);
  void pipeline_task_();
  TaskHandle_t pipeline_task_handle_{nullptr};
  QueueHandle_t publish_queue_{nullptr};
  // Duration of the last pipeline cycle (dequeue..encode). The pacing wait
  // subtracts it from the interval so frames publish at a fixed RATE
  // (interval), not interval + work.
  uint32_t last_work_ms_{0};
  // Guards single_/stream_requesters_ between the pipeline task (reads and
  // consumes) and the API/loop task (sets bits on client actions). Also
  // snapshots scale_num_ and the pacing interval in the same critical
  // section, so runtime entity changes apply at a frame boundary.
  portMUX_TYPE requesters_mux_ = portMUX_INITIALIZER_UNLOCKED;
  // Scratch row buffer for the software vertical flip (one frame row).
  uint8_t *flip_row_buf_{nullptr};

  // PPA hardware downscaling (scale < 100%). The client and the output
  // buffer are created once in setup() - the buffer sized for 75%, the
  // largest reduced size, so runtime scale switches never reallocate. At
  // 100% the PPA is bypassed and the software path runs on the V4L2 buffer.
  uint8_t scale_num_{16};
  uint16_t capture_width_{0};
  uint16_t capture_height_{0};
  ppa_client_handle_t ppa_client_{nullptr};
  uint8_t *scaled_buf_{nullptr};
  size_t scaled_buf_size_{0};
  bool ppa_ready_{false};

  // Callbacks
  CallbackManager<void(std::shared_ptr<camera::CameraImage>)> new_image_callback_{};
  std::vector<camera::CameraListener *> listeners_;
};

extern P4CSICamera *global_p4_csi_camera;

}  // namespace p4_csi_camera
}  // namespace esphome

// Include platform headers so codegen can find the classes
#include "p4_csi_camera_number.h"
#include "p4_csi_camera_select.h"
#include "p4_csi_camera_switch.h"

#endif  // USE_ESP32_VARIANT_ESP32P4
