#include "p4_csi_camera.h"

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/log.h"
#include "esphome/core/hal.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_cache_private.h"
#include "esp_video_init.h"
#include "esp_task_wdt.h"
#include "linux/videodev2.h"
#include "driver/jpeg_encode.h"
#include "ov02c10.h"

// ISP control IDs / structs (V4L2_CID_USER_ESP_ISP_*, esp_video_isp_gamma_t, ...)
#include "esp_video_isp_ioctl.h"
// Private CIDs (V4L2_CID_CAMERA_SENSOR_VTS for the low-light mode)
#include "esp_video_ioctl.h"
// AGC lock/unlock for the manual AE controls
#include "esp_video_isp_pipeline.h"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <math.h>
#include <stdarg.h>

// ---------------------------------------------------------------------------
// Keep the locally provided OV02C10 sensor driver linked in.
//
// ov02c10_sensor.c registers itself with esp_cam_sensor through
// ESP_CAM_SENSOR_DETECT_FN(), which works by dropping a descriptor into the
// .esp_cam_sensor_detect_fn linker section. Nothing ever calls
// ov02c10_detect() directly, so the linker garbage-collects the whole object
// file and the sensor is never auto-detected (the detect array ends up empty).
//
// The upstream esp_cam_sensor component solves this in its CMakeLists.txt with
//     target_link_libraries(${COMPONENT_LIB} INTERFACE "-u <sensor>_detect")
// ESPHome generates its own CMakeLists.txt for the project (it globs every
// .c/.cpp file into a single component) and does not copy component-level
// build files into the build tree, so that flag never reaches the linker.
//
// Referencing ov02c10_detect() from reachable code creates the missing symbol
// reference and forces the object file (and its detect descriptor) to be kept.
// The pointer is volatile so the store cannot be optimised away.
// ---------------------------------------------------------------------------
static volatile const void *ov02c10_driver_keep_alive = nullptr;  // NOLINT

namespace esphome {
namespace p4_csi_camera {

static const char *const TAG = "p4_csi_camera";

// ---------------------------------------------------------------------------
// Sensor-driver diagnostics sink (strong override of the driver's weak
// ov02c10_diag_log). ESP_LOGx emitted from IDF components (esp_cam_sensor's
// OV02C10 driver) never reaches the console in ESPHome builds - verified
// 2026-09-30: ERROR-level diagnostic strings were present in the flashed ELF
// yet printed nothing, and ESPHome drops sdkconfig CONFIG_LOG_MAXIMUM_LEVEL
// overrides during regeneration. Routing through here puts them on the
// component's tag, which provably logs. Lines arrive prefixed "sensor:".
extern "C" void ov02c10_diag_log(const char *fmt, ...) {
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  ESP_LOGE(TAG, "sensor: %s", buf);
}

static constexpr int NUM_FRAME_BUFFERS = 4;
static constexpr uint16_t SENSOR_WIDTH = 1928;
static constexpr uint16_t SENSOR_HEIGHT = 1092;

P4CSICamera *global_p4_csi_camera = nullptr;  // NOLINT

// ===========================================================================
// P4CSICameraImage
// ===========================================================================
// (Header-only: owns its data via a lease on a JPEG slot, so nothing can
// overwrite the bytes while readers are still consuming the image.)

// ===========================================================================
// P4CSICameraImageReader
// ===========================================================================

void P4CSICameraImageReader::set_image(std::shared_ptr<camera::CameraImage> image) {
  this->image_ = std::static_pointer_cast<P4CSICameraImage>(image);
  this->offset_ = 0;
}
size_t P4CSICameraImageReader::available() const {
  if (!this->image_) return 0;
  return this->image_->get_data_length() - this->offset_;
}
uint8_t *P4CSICameraImageReader::peek_data_buffer() {
  if (!this->image_) return nullptr;
  return this->image_->get_data_buffer() + this->offset_;
}
void P4CSICameraImageReader::consume_data(size_t consumed) { this->offset_ += consumed; }
void P4CSICameraImageReader::return_image() {
  this->image_.reset();
  this->offset_ = 0;
}

// ===========================================================================
// P4CSICamera
// ===========================================================================

P4CSICamera::P4CSICamera() { global_p4_csi_camera = this; }

// ===========================================================================
// ISP (M2M) node helpers
//
// esp_video registers the ISP as a separate memory-to-memory V4L2 device
// (/dev/video20 in practice, driver='ISP'). The esp_ipa pipeline built from
// the fork's ov02c10_default.json (ian/agc/adn/aen/acc) drives the ISP's
// gamma and the sensor's internal AE target per frame, and is started inside
// esp_video_init(). This build therefore leaves the ISP curve alone unless a
// non-identity gamma is configured: a manual curve here would fight the aen
// module. The M2M node is never opened for capture, so opening it here does
// not disturb the capture stream.
// ===========================================================================

void P4CSICamera::apply_isp_gamma_() {
  if (this->isp_fd_ < 0) {
    return;
  }

  esp_video_isp_gamma_t gamma = {};
  const double exponent = (double) this->isp_gamma_;

  if (exponent > 0.0 && exponent < 10.0 && exponent != 1.0) {
    // esp_isp_gamma_configure() (IDF >= 5.5, isp_gamma.c) validates the X
    // points and rejects the whole curve unless ALL of the following hold:
    //   - X is strictly increasing,
    //   - every X delta is a power of two,
    //   - the LAST point is exactly 255.
    // Espressif's own sample table (v4l2_cmd_gamma.c: x = i * 16) fails this
    // (pt[0].x == 0 and pt[15].x == 240), which is what produced
    // "ISP_GAMMA: invalid argument: pts->pt[0].x" and EINVAL. The table below
    // is dense near black, where gamma matters most, and satisfies all three
    // rules: deltas 1,1,1,4,8,16,32,64,1,1,2,4,8,16,32,64 sum to 255.
    static const uint8_t GAMMA_X[ISP_GAMMA_CURVE_POINTS_NUM] = {
        1, 2, 3, 7, 15, 31, 63, 127, 128, 129, 131, 135, 143, 159, 191, 255};

    for (int i = 0; i < ISP_GAMMA_CURVE_POINTS_NUM; i++) {
      const int x = GAMMA_X[i];
      // y = (x/255)^gamma * 255. No normalisation gain: full scale maps to
      // full scale by construction, so bright areas are not clipped.
      const double y = pow((double) x / UINT8_MAX, exponent) * UINT8_MAX + 0.5;

      gamma.points[i].x = (uint8_t) x;
      gamma.points[i].y = (uint8_t) (y > UINT8_MAX ? UINT8_MAX : y);
    }
    gamma.enable = true;
  } else {
    // No usable exponent -> leave the hardware curve untouched. Do not send a
    // control at all: enable=false would stop a curve that was never started.
    ESP_LOGI(TAG, "ISP gamma disabled (exponent %.2f)", exponent);
    return;
  }

  struct v4l2_ext_controls controls = {};
  struct v4l2_ext_control control[1] = {};
  controls.ctrl_class = V4L2_CID_USER_CLASS;
  controls.count = 1;
  controls.controls = control;
  control[0].id = V4L2_CID_USER_ESP_ISP_GAMMA;
  control[0].p_u8 = (uint8_t *) &gamma;

  if (ioctl(this->isp_fd_, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
    ESP_LOGW(TAG, "Failed to set ISP gamma (errno=%d)", errno);
    return;
  }

  if (gamma.enable) {
    ESP_LOGI(TAG, "ISP gamma applied (exponent %.2f)", exponent);
  } else {
    ESP_LOGI(TAG, "ISP gamma left at default (exponent %.2f)", exponent);
  }
}

void P4CSICamera::apply_isp_brightness_() {
  if (this->isp_fd_ < 0) {
    return;
  }

  struct v4l2_ext_controls controls = {};
  struct v4l2_ext_control control[1] = {};
  controls.ctrl_class = V4L2_CID_USER_CLASS;
  controls.count = 1;
  controls.controls = control;
  control[0].id = V4L2_CID_BRIGHTNESS;
  control[0].value = this->isp_brightness_;

  if (ioctl(this->isp_fd_, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
    ESP_LOGW(TAG, "Failed to set ISP brightness (errno=%d)", errno);
    return;
  }

  this->isp_brightness_set_ = true;
  ESP_LOGI(TAG, "ISP brightness set to %d", this->isp_brightness_);
}

// Manual AE controls.
//
// Hardware reality check (learned on the board): V4L2_CID_EXPOSURE on the
// OV02C10 shim driver writes the old-generation OmniVision AE-band registers
// (0x3a0f...), and on this sensor they have no visible effect - neither when
// the esp_ipa AGC writes them nor when we do. Brightness control therefore
// lives in software: with AE unlocked, loop() trims the software gain until
// the mean luma matches the AE target. The register write is still performed
// (best effort, harmless), and the AGC lock still stops the AGC from writing
// the register every frame.
// AE lock / AGC control.
//
// Empirical result of the hardware-AE trial (2026-09-28): the prebuilt
// esp_ipa AGC never issues exposure/gain writes - the sensor setters were
// instrumented and stayed silent across scene changes. The AGC is therefore
// permanently disabled here. Exposure control belongs to the software AE
// loop, which since the driver gained real registers steers the sensor's
// exposure time and analog gain directly (see loop()).
void P4CSICamera::set_ae_lock_runtime(bool lock) {
  esp_err_t err = esp_video_isp_pipeline_set_agc_status(ESP_VIDEO_ISP_PIPELINE_AGC_DISABLE);
  if (err != ESP_OK) {
    // Non-fatal: the AGC never writes anyway.
    ESP_LOGD(TAG, "AGC disable returned %s", esp_err_to_name(err));
  }
  this->ae_lock_ = lock;
  ESP_LOGI(TAG, "AE %s (AGC off; software AE over live sensor registers + digital residual)",
           lock ? "locked (frozen)" : "unlocked");
}

void P4CSICamera::set_ae_target_runtime(int target) {
  if (target < 2) {
    target = 2;
  } else if (target > 200) {
    target = 200;
  }
  this->ae_target_ = target;
  ESP_LOGI(TAG, "AE target set to %d (software AE enforces it as final mean luma)", target);
}

void P4CSICamera::set_sw_awb_runtime(bool awb) {
  this->sw_awb_ = awb;
  // No state to reset: the gray-world loop warm-starts from the current
  // sw_wb_* gains on its next frame.
  ESP_LOGI(TAG, "Software auto white balance %s", awb ? "enabled (gray-world)" : "disabled");
}

// ---------------------------------------------------------------------------
// Low-light mode: raise the sensor's frame length (VTS, 0x380e/f) so the AE
// can buy brightness with a longer exposure instead of analog + digital
// gain. The sensor frame rate drops by the same factor (~30 fps / N), which
// is invisible in practice: the processing pipeline needs ~300 ms per full
// frame, so it cannot consume more than ~3 fps anyway.
//
// Ordering: enabling grows the frame first, then the exposure range is
// re-queried so the AE can climb past the old 1156-line ceiling. Disabling
// must CLAMP the exposure below the new frame length BEFORE the VTS shrinks
// (exposure >= frame length would overlap the next frame's readout and
// corrupt the output); the driver clamps too, as a safety net.
static constexpr int32_t OV02C10_TABLE_VTS = 1164;  // 2-lane 1080p table value
static constexpr int32_t OV02C10_EXP_MARGIN = 8;    // lines kept hidden

bool P4CSICamera::set_sensor_vts_(int vts) {
  if (this->video_fd_ < 0) {
    return false;
  }
  struct v4l2_ext_controls controls = {};
  struct v4l2_ext_control control[1] = {};
  controls.ctrl_class = V4L2_CID_CAMERA_CLASS;
  controls.count = 1;
  controls.controls = control;
  control[0].id = V4L2_CID_CAMERA_SENSOR_VTS;
  control[0].value = vts;
  if (ioctl(this->video_fd_, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
    ESP_LOGW(TAG, "VTS write %d lines failed (errno=%d)", vts, errno);
    return false;
  }
  return true;
}

void P4CSICamera::query_ae_ranges_() {
  struct v4l2_query_ext_ctrl qctrl = {};
  qctrl.id = V4L2_CID_EXPOSURE;
  if (ioctl(this->video_fd_, VIDIOC_QUERY_EXT_CTRL, &qctrl) == 0 &&
      qctrl.maximum > qctrl.minimum) {
    this->ae_exp_min_ = qctrl.minimum;
    this->ae_exp_max_ = qctrl.maximum;
    qctrl.id = V4L2_CID_GAIN;
    if (ioctl(this->video_fd_, VIDIOC_QUERY_EXT_CTRL, &qctrl) == 0 &&
        qctrl.maximum >= qctrl.minimum) {
      this->ae_gain_max_idx_ = qctrl.maximum;
      this->ae_regs_ok_ = true;
      ESP_LOGI(TAG, "Sensor AE registers: exposure [%ld..%ld] lines, gain menu [0..%ld] (1.0x-%.1fx)",
               (long) this->ae_exp_min_, (long) this->ae_exp_max_,
               (long) this->ae_gain_max_idx_,
               (16.0f + this->ae_gain_max_idx_) / 16.0f);
      return;
    }
  }
  if (!this->ae_regs_ok_) {
    ESP_LOGW(TAG, "Sensor exposure/gain registers unavailable - AE falls back to digital gain");
  }
}

void P4CSICamera::set_low_light_runtime(bool low_light) {
  if (!this->initialized_) {
    // setup() applies the boot state; nothing sane to switch before that.
    this->low_light_ = low_light;
    return;
  }
  if (low_light == this->low_light_) {
    return;
  }
  if (low_light) {
    // ON: grow the frame length first (exposure range then re-queries
    // larger), the AE climbs into it on its own.
    const int vts = OV02C10_TABLE_VTS * this->low_light_vts_mult_;
    if (!this->set_sensor_vts_(vts)) {
      // State stays off; the switch entity will still show "on", which
      // self-corrects on the next toggle. Failure here is not expected
      // (same fd every other control write uses).
      return;
    }
    this->low_light_ = true;
    this->query_ae_ranges_();
    // Sensor fps = pclk / (HTS * VTS) = 80 MHz / 2280 / VTS ~= 35090 / VTS
    // (30.1 fps at the table VTS 1164).
    ESP_LOGI(TAG, "Low light ON: VTS %d -> %d lines (x%d), max exposure %d lines (~%d ms), sensor ~%.1f fps",
             (int) OV02C10_TABLE_VTS, vts, this->low_light_vts_mult_,
             (int) (vts - OV02C10_EXP_MARGIN), (int) ((vts - OV02C10_EXP_MARGIN) * 28500 / 1000000),
             35090.0f / vts);
  } else {
    // OFF: clamp the AE's exposure tracking below the new frame length
    // BEFORE shrinking it (the AE loop may fire between the V4L2 write and
    // the clamp otherwise).
    const int new_max = OV02C10_TABLE_VTS - OV02C10_EXP_MARGIN;
    if (this->ae_exp_lines_ > new_max) {
      struct v4l2_ext_controls controls = {};
      struct v4l2_ext_control control[1] = {};
      controls.ctrl_class = V4L2_CID_CAMERA_CLASS;
      controls.count = 1;
      controls.controls = control;
      control[0].id = V4L2_CID_EXPOSURE;
      control[0].value = new_max;
      if (ioctl(this->video_fd_, VIDIOC_S_EXT_CTRLS, &controls) == 0) {
        this->ae_exp_lines_ = new_max;
      }
    }
    if (!this->set_sensor_vts_(OV02C10_TABLE_VTS)) {
      return;
    }
    this->low_light_ = false;
    this->query_ae_ranges_();
    ESP_LOGI(TAG, "Low light OFF: VTS back to %d lines, sensor ~30 fps", (int) OV02C10_TABLE_VTS);
  }
}

void P4CSICamera::set_scale(float scale) {
  // YAML boot default (float) -> PPA 1/16-step numerator.
  if (scale <= 0.25f + 0.01f) {
    this->scale_num_ = 4;
  } else if (scale <= 0.5f + 0.01f) {
    this->scale_num_ = 8;
  } else if (scale <= 0.75f + 0.01f) {
    this->scale_num_ = 12;
  } else {
    this->scale_num_ = 16;
  }
}

void P4CSICamera::set_max_framerate_runtime(float fps) {
  if (fps < 0.5f) {
    fps = 0.5f;
  } else if (fps > 10.0f) {
    fps = 10.0f;
  }
  this->max_update_interval_ = (uint32_t) (1000.0f / fps);
  ESP_LOGI(TAG, "Max framerate set to %.1f fps (interval %ums)", fps,
           (unsigned) this->max_update_interval_);
}

// One gray-world AWB update for a single channel: move the gain 25% toward
// the gray-world target, clamped to [0.5, 2.0], ignoring targets within the
// 2% deadband.
void P4CSICamera::awb_step_(float target, float *gain) {
  if (target < 0.5f) {
    target = 0.5f;
  } else if (target > 2.0f) {
    target = 2.0f;
  }
  if (fabsf(target - *gain) < 0.02f) {
    return;
  }
  *gain += 0.25f * (target - *gain);
}

// Build the three fused per-channel LUTs. Each entry maps a raw RGB565
// component value straight to its final 5/6-bit output, with the white
// balance gain and the tone curve
//   out = clamp(((in/255)^gamma) * gain * 255 + black)
// already baked in. The per-pixel loop then only unpacks, does three table
// lookups and repacks - no multiplies, no clamps.
//
// Rebuilt every frame by the pipeline task: 128 entries of pow() is
// negligible (~tens of microseconds) and it makes runtime changes (WB number
// entities, the AE gain loop, the AWB loop) apply on the very next frame
// without any dirty-flag bookkeeping.
void P4CSICamera::build_channel_luts_() {
  // Snapshot the parameters once (runtime setters write aligned 32-bit
  // values from other tasks; a torn *set* between two entries of one rebuild
  // is impossible because each float load below happens before the loops).
  const double gamma = (double) this->sw_gamma_;
  const double gain = (double) this->sw_gain_;
  const int black = this->sw_black_;
  const float wb_r = this->sw_wb_r_;
  const float wb_g = this->sw_wb_g_;
  const float wb_b = this->sw_wb_b_;

  // 256-entry tone curve, applied after the WB gain.
  uint8_t tone[256];
  for (int i = 0; i < 256; i++) {
    double v = pow((double) i / 255.0, gamma) * gain * 255.0;
    v += (double) black;
    if (v < 0.0) {
      v = 0.0;
    } else if (v > 255.0) {
      v = 255.0;
    }
    tone[i] = (uint8_t) (v + 0.5);
  }

  // Fuse: raw index -> 8-bit expand -> *WB -> clamp -> tone -> final bits.
  for (int i = 0; i < 32; i++) {
    const uint32_t r8 = ((uint32_t) i << 3) | ((uint32_t) i >> 2);
    uint32_t v = (uint32_t) (r8 * wb_r + 0.5f);
    if (v > 255) v = 255;
    this->lut_r_[i] = tone[v] >> 3;
  }
  for (int i = 0; i < 64; i++) {
    const uint32_t g8 = ((uint32_t) i << 2) | ((uint32_t) i >> 4);
    uint32_t v = (uint32_t) (g8 * wb_g + 0.5f);
    if (v > 255) v = 255;
    this->lut_g_[i] = tone[v] >> 2;
  }
  for (int i = 0; i < 32; i++) {
    const uint32_t b8 = ((uint32_t) i << 3) | ((uint32_t) i >> 2);
    uint32_t v = (uint32_t) (b8 * wb_b + 0.5f);
    if (v > 255) v = 255;
    this->lut_b_[i] = tone[v] >> 3;
  }
}

void P4CSICamera::setup() {
  ESP_LOGI(TAG, "Setting up ESP32-P4 CSI Camera (OV02C10) via esp_video...");
  ESP_LOGI(TAG, "  Data lanes: %d", this->data_lanes_);
  ESP_LOGI(TAG, "  Max update interval: %u ms", (unsigned) this->max_update_interval_);

  // Force the OV02C10 sensor driver to be linked in (see comment near the top
  // of this file). Without a real reference the linker drops ov02c10_sensor.c
  // and esp_cam_sensor auto-detection finds no sensors.
  ov02c10_driver_keep_alive = reinterpret_cast<const void *>(&ov02c10_detect);
  ESP_LOGD(TAG, "OV02C10 detect fn @ %p", ov02c10_driver_keep_alive);

  // Step 1: Initialize the video subsystem (handles CSI + ISP + sensor detection)
  esp_video_init_csi_config_t csi_config = {};
  csi_config.sccb_config.init_sccb = true;  // Let esp_video manage sensor I2C
  csi_config.sccb_config.i2c_config.port = 0;  // Port 0 - same as where sensor lives
  csi_config.sccb_config.i2c_config.scl_pin = (gpio_num_t)8;
  csi_config.sccb_config.i2c_config.sda_pin = (gpio_num_t)7;
  csi_config.sccb_config.freq = 100000;
  csi_config.reset_pin = (gpio_num_t)-1;  // No reset pin
  csi_config.pwdn_pin = (gpio_num_t)-1;   // No power down pin
  // With a mipi_dsi display the YAML esp_ldo component owns LDO channel 3
  // (both PHYs run from it); esp_video's own acquire would then fail and
  // take the camera down. See set_dont_init_ldo.
  csi_config.dont_init_ldo = this->dont_init_ldo_;

  esp_video_init_config_t cam_config = {};
  cam_config.csi = &csi_config;

  esp_err_t err = esp_video_init(&cam_config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_video_init failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }
  ESP_LOGI(TAG, "esp_video initialized successfully");

  // Probe /dev/videoN for a real V4L2 capture device.
  //
  // NOTE: opendir("/dev") does NOT work on ESP-IDF — the VFS has no enumerable
  // /dev directory, only individually registered device nodes. So we must probe
  // known names. esp_video registers several nodes (MIPI-CSI, ISP, ISP pipeline
  // controller, ...) and the capture node index is NOT stable, so we scan a
  // range and validate each candidate with VIDIOC_QUERYCAP.
  {
    char path[32];
    for (int i = 0; i < 32; i++) {
      // Keep scanning until BOTH the capture node and the ISP control node are
      // found. The ISP node index is higher than the capture node's, so we must
      // not stop as soon as the capture device is picked up.
      if (this->video_fd_ >= 0 && this->isp_fd_ >= 0) {
        break;
      }

      snprintf(path, sizeof(path), "/dev/video%d", i);

      int fd = open(path, O_RDWR | O_NONBLOCK, 0);
      if (fd < 0) {
        ESP_LOGD(TAG, "  %s: open failed (errno=%d)", path, errno);
        continue;
      }

      struct v4l2_capability cap = {};
      if (ioctl(fd, VIDIOC_QUERYCAP, &cap) != 0) {
        ESP_LOGD(TAG, "  %s: VIDIOC_QUERYCAP failed (errno=%d)", path, errno);
        close(fd);
        continue;
      }

      ESP_LOGI(TAG, "  %s: driver='%s' card='%s' caps=0x%08lx",
               path, cap.driver, cap.card, (unsigned long) cap.capabilities);

      // Remember the ISP meta node so we can drive its gamma and brightness
      // controls. Its caps are META_CAPTURE|EXT_PIX_FORMAT|STREAMING (see
      // esp_video_isp_device.c), NOT VIDEO_CAPTURE and NOT VIDEO_M2M_MPLANE.
      // It is not an image capture device, so keep scanning afterwards.
      if (this->isp_fd_ < 0 && (cap.capabilities & V4L2_CAP_META_CAPTURE) &&
          strcmp((const char *) cap.driver, "ISP") == 0) {
        ESP_LOGI(TAG, "  %s: using as ISP control node (fd=%d)", path, fd);
        this->isp_fd_ = fd;
        continue;
      }

      if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) {
        ESP_LOGD(TAG, "  %s: not a capture device, skipping", path);
        close(fd);
        continue;
      }

      if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
        ESP_LOGW(TAG, "  %s: capture device without V4L2_CAP_STREAMING", path);
      }

      ESP_LOGI(TAG, "Selected capture device %s (fd=%d)", path, fd);
      this->video_fd_ = fd;
    }
  }

  if (this->video_fd_ < 0) {
    ESP_LOGE(TAG, "No V4L2 capture device found under /dev/video*");
    this->mark_failed();
    return;
  }

  // Step 3: Set the pixel format to RGB565
  struct v4l2_format fmt = {};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(this->video_fd_, VIDIOC_G_FMT, &fmt) != 0) {
    ESP_LOGE(TAG, "VIDIOC_G_FMT failed: errno=%d", errno);
    this->mark_failed();
    return;
  }

  ESP_LOGI(TAG, "Default format: %lux%lu, pixfmt=0x%08lx",
           (unsigned long) fmt.fmt.pix.width, (unsigned long) fmt.fmt.pix.height,
           (unsigned long) fmt.fmt.pix.pixelformat);

  // Log the pixel format as a FourCC string for readability
  char fourcc[5] = {};
  fourcc[0] = (char) ((fmt.fmt.pix.pixelformat >> 0) & 0xFF);
  fourcc[1] = (char) ((fmt.fmt.pix.pixelformat >> 8) & 0xFF);
  fourcc[2] = (char) ((fmt.fmt.pix.pixelformat >> 16) & 0xFF);
  fourcc[3] = (char) ((fmt.fmt.pix.pixelformat >> 24) & 0xFF);
  ESP_LOGI(TAG, "Default pixfmt FourCC: '%s'", fourcc);

  // Request RGB565 output format
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
  if (ioctl(this->video_fd_, VIDIOC_S_FMT, &fmt) != 0) {
    ESP_LOGW(TAG, "VIDIOC_S_FMT RGB565 failed, using default format");
  }

  // Re-read format to see what we actually got
  if (ioctl(this->video_fd_, VIDIOC_G_FMT, &fmt) == 0) {
    fourcc[0] = (char) ((fmt.fmt.pix.pixelformat >> 0) & 0xFF);
    fourcc[1] = (char) ((fmt.fmt.pix.pixelformat >> 8) & 0xFF);
    fourcc[2] = (char) ((fmt.fmt.pix.pixelformat >> 16) & 0xFF);
    fourcc[3] = (char) ((fmt.fmt.pix.pixelformat >> 24) & 0xFF);
    ESP_LOGI(TAG, "Actual format after S_FMT: %lux%lu, pixfmt='%s' (0x%08lx)",
             (unsigned long) fmt.fmt.pix.width, (unsigned long) fmt.fmt.pix.height, fourcc,
             (unsigned long) fmt.fmt.pix.pixelformat);
  }

  this->frame_width_ = fmt.fmt.pix.width;
  this->frame_height_ = fmt.fmt.pix.height;
  ESP_LOGI(TAG, "Using format: %dx%d", this->frame_width_, this->frame_height_);

  // Step 4: Request frame buffers
  struct v4l2_requestbuffers req = {};
  req.count = NUM_FRAME_BUFFERS;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;

  if (ioctl(this->video_fd_, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE(TAG, "VIDIOC_REQBUFS failed");
    this->mark_failed();
    return;
  }

  // Step 5: Map frame buffers
  for (int i = 0; i < NUM_FRAME_BUFFERS; i++) {
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;

    if (ioctl(this->video_fd_, VIDIOC_QUERYBUF, &buf) != 0) {
      ESP_LOGE(TAG, "VIDIOC_QUERYBUF failed for buf %d", i);
      this->mark_failed();
      return;
    }

    this->frame_buffers_[i] = (uint8_t *)mmap(NULL, buf.length,
        PROT_READ | PROT_WRITE, MAP_SHARED, this->video_fd_, buf.m.offset);
    if (this->frame_buffers_[i] == nullptr) {
      ESP_LOGE(TAG, "mmap failed for buf %d", i);
      this->mark_failed();
      return;
    }
    this->frame_buf_size_ = buf.length;

    // Queue the buffer
    if (ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE(TAG, "VIDIOC_QBUF failed for buf %d", i);
      this->mark_failed();
      return;
    }
  }

  ESP_LOGI(TAG, "Mapped %d frame buffers (%d bytes each)", NUM_FRAME_BUFFERS, this->frame_buf_size_);

  // Step 6: Start streaming
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(this->video_fd_, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "VIDIOC_STREAMON failed");
    this->mark_failed();
    return;
  }
  ESP_LOGI(TAG, "Video streaming started!");

  // Apply ISP-level tone/colour controls.
  //
  // This must happen AFTER the capture stream starts: esp_video initialises the
  // ISP hardware (including loading its default gamma table) when the MIPI-CSI
  // device is brought up. Setting gamma before that point would be overwritten.
  this->apply_isp_gamma_();
  this->apply_isp_brightness_();

  // Query the sensor's real exposure/gain ranges for the software AE loop
  // (the OV02C10 driver exposes coarse integration in lines and an analog
  // gain menu; esp_video maps both to V4L2 controls on the capture node).
  this->query_ae_ranges_();

  // Apply the boot-time low-light state (grows the sensor frame length so
  // the AE's exposure ceiling rises with it; see set_low_light_runtime).
  if (this->low_light_) {
    this->set_low_light_runtime(true);
  }

  // Apply the boot-time AE state: the esp_ipa AGC is permanently disabled
  // (disabled keeps a single owner of the sensor registers); the software
  // AE loop owns exposure and is active whenever ae_lock_ is off.
  this->set_ae_lock_runtime(this->ae_lock_);

  // Note: Flip/mirror is applied in software during the loop() frame processing.
  // V4L2_CID_VFLIP/HFLIP are not supported by this sensor driver.

  // Note: White balance is done in software in loop() (sw_wb_* gains, with
  // optional gray-world automation via sw_awb). There is no hardware AWB on
  // this chip revision and the V4L2 AWB controls do not exist here.

  // Step 7: Init JPEG encoder
  jpeg_encode_engine_cfg_t jpeg_cfg = {};
  jpeg_cfg.timeout_ms = 1000;
  err = jpeg_new_encoder_engine(&jpeg_cfg, &this->jpeg_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "JPEG encoder init failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  // Allocate the rotating JPEG output slots. Each slot gets its own aligned
  // buffer and a lease (a shared_ptr with a no-op deleter - the memory lives
  // for the lifetime of the device). The lease's use_count is what makes a
  // slot "free": only the slot itself holds it until a published image adds
  // a reader-owned reference.
  jpeg_encode_memory_alloc_cfg_t mem_cfg = {};
  mem_cfg.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
  for (int i = 0; i < NUM_JPEG_SLOTS; i++) {
    JpegSlot &slot = this->jpeg_slots_[i];
    slot.data = (uint8_t *) jpeg_alloc_encoder_mem(JPEG_SLOT_HINT, &mem_cfg, &slot.cap);
    if (slot.data == nullptr) {
      ESP_LOGE(TAG, "Failed to alloc JPEG output slot %d", i);
      this->mark_failed();
      return;
    }
    slot.lease = std::shared_ptr<uint8_t>(slot.data, [](uint8_t *) {});
  }
  ESP_LOGI(TAG, "Allocated %d JPEG output slots of %zu bytes", NUM_JPEG_SLOTS,
           this->jpeg_slots_[0].cap);

  // Scratch buffer for the software vertical flip (one row). Allocated once
  // instead of per-frame alloca() so the pipeline task's stack stays small.
  this->flip_row_buf_ = (uint8_t *) malloc(this->frame_width_ * 2);
  if (this->flip_row_buf_ == nullptr) {
    ESP_LOGE(TAG, "Failed to alloc flip row buffer");
    this->mark_failed();
    return;
  }

  // PPA downscaling setup. The client and output buffer are created once,
  // unconditionally: the buffer is sized for 75% (the largest reduced size,
  // ~2.3 MB) so the runtime scale select never needs to reallocate. Smaller
  // scales use a prefix of the buffer. Failure only disables the reduced
  // sizes (the camera keeps working at 100%).
  this->capture_width_ = this->frame_width_;
  this->capture_height_ = this->frame_height_;
  {
    const uint32_t max_w = (uint32_t) this->capture_width_ * 12 / 16;
    const uint32_t max_h = (uint32_t) this->capture_height_ * 12 / 16;
    size_t alignment = 0;
    ppa_client_config_t ppa_cfg = {};
    ppa_cfg.oper_type = PPA_OPERATION_SRM;
    ppa_cfg.max_pending_trans_num = 1;
    if (ppa_register_client(&ppa_cfg, &this->ppa_client_) != ESP_OK) {
      ESP_LOGW(TAG, "PPA client registration failed - resolution scale disabled (running at 100%%)");
    } else if (esp_cache_get_alignment(MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA, &alignment) != ESP_OK ||
               alignment == 0) {
      ESP_LOGW(TAG, "Cache alignment query failed - resolution scale disabled (running at 100%%)");
    } else {
      this->scaled_buf_size_ = (max_w * max_h * 2 + alignment - 1) / alignment * alignment;
      this->scaled_buf_ = (uint8_t *) heap_caps_aligned_alloc(alignment, this->scaled_buf_size_,
                                                              MALLOC_CAP_SPIRAM);
      if (this->scaled_buf_ == nullptr) {
        ESP_LOGW(TAG, "Scaled buffer alloc failed (%zu bytes) - resolution scale disabled (running at 100%%)",
                 this->scaled_buf_size_);
        this->scaled_buf_size_ = 0;
      } else {
        this->ppa_ready_ = true;
        ESP_LOGI(TAG, "PPA scaling ready (buffer %zu bytes)", this->scaled_buf_size_);
      }
    }
  }

  this->initialized_ = true;
  ESP_LOGI(TAG, "Camera initialized successfully! Streaming %dx%d", this->frame_width_, this->frame_height_);

  // Finished frames are handed to loop() through this queue; see the
  // PublishItem comment in the header for why publishing must run on
  // loopTask and not in the pipeline task.
  this->publish_queue_ = xQueueCreate(4, sizeof(PublishItem));
  if (this->publish_queue_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create publish queue");
    this->mark_failed();
    return;
  }

  // Start the pipeline task (see its declaration in the header for why this
  // must not run in loop()). Core 0: loopTask (and with it, LVGL) is pinned
  // to core 1. Priority 2: above idle, below the network tasks.
  if (xTaskCreatePinnedToCore(&P4CSICamera::pipeline_task_trampoline_, "cam_pipeline", 8192, this, 2,
                              &this->pipeline_task_handle_, 0) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create pipeline task");
    this->mark_failed();
    return;
  }
  ESP_LOGI(TAG, "Pipeline task started on core 0");
}

void P4CSICamera::loop() {
  // Publish finished frames on loopTask: the API connection mutates its
  // CameraImageReader from the image callback and reads it in loop() - both
  // sides must run on the same task (see PublishItem in the header).
  if (this->publish_queue_ == nullptr) {
    return;
  }
  PublishItem item;
  while (xQueueReceive(this->publish_queue_, &item, 0) == pdTRUE) {
    // Real shared_ptr copy (constructor, refcount++) from the slot - never
    // through the memcpy-ing queue (see PublishItem in the header). The slot
    // stays reserved until this image and its last reader are gone.
    std::shared_ptr<uint8_t> lease = this->jpeg_slots_[item.slot_index].lease;
    auto image = std::make_shared<P4CSICameraImage>(item.data, item.length, item.requesters,
                                                    std::move(lease));
    this->current_image_ = image;
    this->new_image_callback_.call(image);
    for (auto *listener : this->listeners_) {
      listener->on_camera_image(image);
    }
    this->current_image_.reset();
  }
}

void P4CSICamera::pipeline_task_trampoline_(void *self) {
  static_cast<P4CSICamera *>(self)->pipeline_task_();
}

void P4CSICamera::pipeline_task_() {
  while (true) {
    // Pacing: wait for the remaining interval unless a single-shot request
    // is pending (those capture immediately). A notify from request_image()/
    // start_stream() wakes the wait early, so snapshots don't sit out the
    // 10 s idle cadence and stream starts are instant. The scale snapshot
    // rides in the same critical section: entity changes apply at the next
    // frame boundary, never mid-frame.
    uint8_t single;
    uint8_t stream;
    uint8_t scale_num;
    portENTER_CRITICAL(&this->requesters_mux_);
    single = this->single_requesters_;
    stream = this->stream_requesters_;
    scale_num = this->scale_num_;
    portEXIT_CRITICAL(&this->requesters_mux_);

    const uint32_t interval = stream != 0 ? this->max_update_interval_ : this->idle_update_interval_;
    const uint32_t now = millis();
    const uint32_t elapsed = now - (uint32_t) this->last_update_;
    // Fixed-rate pacing: aim to PUBLISH at last_update_ + interval. The
    // previous cycle's measured duration (last_work_ms_) is the work
    // estimate, so the wait is shortened by it - a fixed-delay wait here
    // would add the whole processing time on top of the interval (observed
    // as ~860 ms cadence at a 500 ms setting).
    const uint32_t reserve = elapsed + this->last_work_ms_;
    if (single == 0 && reserve < interval) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(interval - reserve));
      continue;  // re-read requesters/interval: a stream may have started
    }

    const bool needs_image = single != 0;
    const bool streaming = stream != 0;

    // Dequeue a frame
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;

    if (ioctl(this->video_fd_, VIDIOC_DQBUF, &buf) != 0) {
      if (errno != EAGAIN) {
        ESP_LOGW(TAG, "VIDIOC_DQBUF failed: errno=%d", errno);
      }
      // No frame ready yet (or all in flight): poll again shortly. The
      // pacing clock is NOT advanced, so the scheduled cadence is kept.
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    uint32_t t_proc_start = millis();
    uint8_t *frame_data = this->frame_buffers_[buf.index];
    size_t frame_size = buf.bytesused > 0 ? buf.bytesused : this->frame_buf_size_;

    // Output geometry for this frame. At 100% everything runs on the V4L2
    // buffer directly; below that the PPA scales (and mirrors, replacing
    // the software flips) into the scratch buffer by DMA, and the sensor
    // buffer goes straight back to the V4L2 queue.
    const bool via_ppa = this->ppa_ready_ && scale_num < 16;
    uint16_t out_w = this->frame_width_;
    uint16_t out_h = this->frame_height_;
    bool buf_requeued = false;
    if (via_ppa) {
      out_w = (uint16_t) ((uint32_t) this->capture_width_ * scale_num / 16);
      out_h = (uint16_t) ((uint32_t) this->capture_height_ * scale_num / 16);

      ppa_srm_oper_config_t srm = {};
      srm.in.buffer = frame_data;
      srm.in.pic_w = this->capture_width_;
      srm.in.pic_h = this->capture_height_;
      srm.in.block_w = this->capture_width_;
      srm.in.block_h = this->capture_height_;
      srm.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
      srm.out.buffer = this->scaled_buf_;
      srm.out.buffer_size = this->scaled_buf_size_;
      srm.out.pic_w = out_w;
      srm.out.pic_h = out_h;
      srm.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
      // scale factor as num/16 (exact for 12/8/4)
      srm.scale_x = (float) scale_num / 16.0f;
      srm.scale_y = srm.scale_x;
      // Flip switches fold into the same DMA op while scaling.
      srm.mirror_x = this->horizontal_flip_;
      srm.mirror_y = this->vertical_flip_;
      srm.mode = PPA_TRANS_MODE_BLOCKING;
      esp_err_t perr = ppa_do_scale_rotate_mirror(this->ppa_client_, &srm);
      if (perr != ESP_OK) {
        ESP_LOGW(TAG, "PPA scale to %ux%u failed: %s - skipping frame", out_w, out_h,
                 esp_err_to_name(perr));
        if (ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
          ESP_LOGW(TAG, "VIDIOC_QBUF failed");
        }
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
      }
      if (ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
        ESP_LOGW(TAG, "VIDIOC_QBUF failed");
      }
      buf_requeued = true;
      frame_data = this->scaled_buf_;
      frame_size = (size_t) out_w * out_h * 2;
    }

    // Apply software white balance (+ optional gray-world automation) and tone
    // mapping to RGB565 data. The ISP demosaic produces a green-biased image
    // and this board (pre-ECO5) has no hardware WB gain module, so colour is
    // corrected here, where the result is deterministic and directly
    // observable. The esp_ipa pipeline keeps owning gamma and the sensor AE.
    //
    // RGB565 layout (little-endian ESP32-P4): byte[0] = GGGB BBBB, byte[1] = RRRR RGGG
    // so as a uint16_t: bits 15-11 = R (5), bits 10-5 = G (6), bits 4-0 = B (5).
    {
      // Fuse WB + tone curve into the per-channel LUTs for this frame (also
      // picks up runtime AE/AWB/number-entity changes with zero bookkeeping).
      this->build_channel_luts_();

      uint16_t *pixels = (uint16_t *)frame_data;
      size_t num_pixels = frame_size / 2;

      ++this->frame_count_;

      // Raw (pre-WB, pre-curve) statistics for the AE/AWB loops and the
      // periodic log lines, accumulated inside the single processing pass
      // (a separate stats sweep cost a second full PSRAM frame walk and a
      // ~1.2 s stall on every 50th frame). Sums are kept as 5/6-bit index
      // sums: the 8-bit expansion is linear ((x<<3)|(x>>2) = 8.25x,
      // (x<<2)|(x>>4) = 4.0625x), so mean_8bit = mean_index * factor
      // exactly. uint32_t cannot overflow: 1928*1092 pixels * 63 < 2^32.
      uint32_t sum_r5 = 0;
      uint32_t sum_g6 = 0;
      uint32_t sum_b5 = 0;
      // Pixels with at least one saturated output channel: tells the AE loop
      // when more gain would only blow out highlights.
      uint32_t sat_px = 0;
      // Min/max of the raw green index and a 16-bucket histogram of it.
      uint32_t lo_idx = 63;
      uint32_t hi_idx = 0;
      uint32_t buckets[16] = {};

      // Two RGB565 pixels per 32-bit load/store. The pass is memory-bound
      // (4 MB PSRAM read-modify-write under the DSI framebuffer's DMA
      // traffic), and halving the number of memory operations is the
      // cheapest large win. Little-endian layout: the LOW halfword is the
      // first pixel in memory.
      uint32_t *px32 = (uint32_t *) pixels;
      const size_t num_pairs = num_pixels / 2;
      for (size_t p = 0; p < num_pairs; p++) {
        const uint32_t t = px32[p];

        const uint32_t r5a = (t >> 11) & 0x1F;
        const uint32_t g6a = (t >> 5) & 0x3F;
        const uint32_t b5a = t & 0x1F;
        const uint32_t r5b = (t >> 27) & 0x1F;
        const uint32_t g6b = (t >> 21) & 0x3F;
        const uint32_t b5b = (t >> 16) & 0x1F;

        sum_r5 += r5a + r5b;
        sum_g6 += g6a + g6b;
        sum_b5 += b5a + b5b;
        buckets[g6a >> 2]++;
        buckets[g6b >> 2]++;
        if (g6a < lo_idx) lo_idx = g6a;
        if (g6a > hi_idx) hi_idx = g6a;
        if (g6b < lo_idx) lo_idx = g6b;
        if (g6b > hi_idx) hi_idx = g6b;

        // WB + tone curve via the fused per-channel LUTs; entries already
        // hold the final 5/6-bit values.
        const uint32_t ra = this->lut_r_[r5a];
        const uint32_t ga = this->lut_g_[g6a];
        const uint32_t ba = this->lut_b_[b5a];
        const uint32_t rb = this->lut_r_[r5b];
        const uint32_t gb = this->lut_g_[g6b];
        const uint32_t bb = this->lut_b_[b5b];

        if (ra == 31 || ga == 63 || ba == 31 || rb == 31 || gb == 63 || bb == 31) {
          sat_px++;
        }

        px32[p] = ((rb << 11) | (gb << 5) | bb) << 16 | ((ra << 11) | (ga << 5) | ba);
      }
      // Odd tail (frame sizes here are even; kept for safety).
      if (num_pixels & 1) {
        const uint16_t px = pixels[num_pixels - 1];
        const uint32_t r5 = (px >> 11) & 0x1F;
        const uint32_t g6 = (px >> 5) & 0x3F;
        const uint32_t b5 = px & 0x1F;
        sum_r5 += r5;
        sum_g6 += g6;
        sum_b5 += b5;
        buckets[g6 >> 2]++;
        if (g6 < lo_idx) lo_idx = g6;
        if (g6 > hi_idx) hi_idx = g6;
        const uint32_t r = this->lut_r_[r5];
        const uint32_t g = this->lut_g_[g6];
        const uint32_t b = this->lut_b_[b5];
        if (r == 31 || g == 63 || b == 31) {
          sat_px++;
        }
        pixels[num_pixels - 1] = (uint16_t) ((r << 11) | (g << 5) | b);
      }

      // Periodic stats logging (frames 1-5, then every 50th; the very first
      // frame after stream start is usually black, so a one-shot on frame 1
      // would be misleading). Everything below comes from the counters the
      // pass already accumulated - no extra frame walk.
      if ((this->frame_count_ <= 5 || this->frame_count_ % 50 == 0) && num_pixels > 0) {
        const float n = (float) num_pixels;
        const float mean_r = (float) sum_r5 * 8.25f / n;
        const float mean_g = (float) sum_g6 * 4.0625f / n;
        const float mean_b = (float) sum_b5 * 8.25f / n;
        ESP_LOGI(TAG, "Input luma (pre-curve): min=%u max=%u mean=%u",
                 (unsigned) (lo_idx * 4.0625f + 0.5f), (unsigned) (hi_idx * 4.0625f + 0.5f),
                 (unsigned) (mean_g + 0.5f));
        ESP_LOGI(TAG, "Channel means (pre-WB): r=%u g=%u b=%u", (unsigned) (mean_r + 0.5f),
                 (unsigned) (mean_g + 0.5f), (unsigned) (mean_b + 0.5f));
        if (mean_r > 0.0f && mean_b > 0.0f) {
          ESP_LOGI(TAG, "WB hint for neutral grey: wb_r=%.2f wb_b=%.2f", mean_g / mean_r,
                   mean_g / mean_b);
        }
        ESP_LOGD(TAG, "  histogram 16x16: %u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u",
                 (unsigned) buckets[0], (unsigned) buckets[1], (unsigned) buckets[2], (unsigned) buckets[3],
                 (unsigned) buckets[4], (unsigned) buckets[5], (unsigned) buckets[6], (unsigned) buckets[7],
                 (unsigned) buckets[8], (unsigned) buckets[9], (unsigned) buckets[10], (unsigned) buckets[11],
                 (unsigned) buckets[12], (unsigned) buckets[13], (unsigned) buckets[14], (unsigned) buckets[15]);
      }

      // Gray-world auto white balance and software auto exposure, both driven
      // by the means of the just-measured (pre-WB, pre-curve) frame and both
      // deliberately sluggish so lighting steps don't pump the image.
      //
      // AWB assumes the scene average is neutral and steers each channel's
      // gain until its mean matches the overall mean. 2% deadband; frozen on
      // very dark or blown-out frames where the means are noise.
      //
      // Software AE over the sensor's REAL registers, with digital-gain
      // fallback. The measurement (pre-WB, pre-curve green mean) responds
      // to exposure/gain writes with ~1-2 frames of sensor latency; the
      // 25% IIR handles that. Digital gain (sw_gain) stays at its YAML
      // value when the registers work - real analog gain beats post-ADC
      // multiplication for noise.
      const bool sw_ae_active = !this->ae_lock_;
      if ((this->sw_awb_ || sw_ae_active) && num_pixels > 0) {
        // Convert the 5/6-bit index means to 8-bit means (linear expansion,
        // see the sums comment above).
        const float mean_r = (float) sum_r5 * 8.25f / (float) num_pixels;
        const float mean_g = (float) sum_g6 * 4.0625f / (float) num_pixels;
        const float mean_b = (float) sum_b5 * 8.25f / (float) num_pixels;

        if (this->sw_awb_ && mean_g >= 24.0f && mean_g <= 240.0f && mean_r > 0.0f && mean_b > 0.0f) {
          const float reference = (mean_r + mean_g + mean_b) / 3.0f;
          this->awb_step_(reference / mean_r, &this->sw_wb_r_);
          this->awb_step_(reference / mean_g, &this->sw_wb_g_);
          this->awb_step_(reference / mean_b, &this->sw_wb_b_);

          if (this->frame_count_ % 50 == 0) {
            ESP_LOGI(TAG, "AWB gains: r=%.3f g=%.3f b=%.3f (channel means r=%.0f g=%.0f b=%.0f)",
                     this->sw_wb_r_, this->sw_wb_g_, this->sw_wb_b_, mean_r, mean_g, mean_b);
          }
        }

        if (sw_ae_active && mean_g > 3.0f) {
          const float target = (float) this->ae_target_;
          const float wb_avg = (this->sw_wb_r_ + this->sw_wb_g_ + this->sw_wb_b_) / 3.0f;
          // Estimated final mean luma (gamma 1.0 assumed; the IIR absorbs
          // moderate curve deviations).
          const float current_output = mean_g * wb_avg * this->sw_gain_;
          // Total required change (no damping - each stage takes its share
          // below).
          float raw_err = target / current_output;
          // Already clipping highlights: hold sensitivity instead of
          // brightening further.
          const bool clipped = sat_px > num_pixels / 32;  // >3% saturated
          if (clipped && raw_err > 1.0f) {
            raw_err = 1.0f;
          }

          if (fabsf(raw_err - 1.0f) > 0.02f) {
            float covered = 1.0f;  // sensor share of raw_err, actually applied

            if (this->ae_regs_ok_) {
              // Stage 1 - sensor registers, 25% IIR (the measurement would
              // react to register writes with ~1-2 frames of sensor
              // latency). Exposure first, analog gain second.
              //
              // VERDICT HISTORY: the 2026-09-28 "writes are ACKed but
              // INERT" conclusion was a misdiagnosis - its instrumentation
              // was compiled out (ESPHome silences every IDF-component log;
              // see the ov02c10_diag_log hook) and the histogram evidence
              // was misread. FALSIFIED 2026-09-30 with visible logging:
              // closed-loop convergence mid-range in a bright scene
              // (exposure 856 lines / analog 9.9x / digital 0.94x, luma on
              // target), dim-scene climb (1156 lines / analog 11.1x /
              // digital 1.26x), every write read back exactly, no drift,
              // and the 0x300c revision byte = 0x43 - the same silicon the
              // mainline Linux ov02c10 driver targets. The registers are
              // live; analog gain (clean, pre-ADC) carries the load and
              // stage 2 only covers the residual. The 0x3503/0x5000
              // manual-mode write that once killed the stream stays
              // reverted - Linux proves no unlock is needed (0x5000 bit 7
              // gates an essential ISP path, not auto-exposure).
              const float sens_before =
                  (float) this->ae_exp_lines_ * this->ae_gain_mult_;
              const float sens_step = sens_before * (1.0f + 0.25f * (raw_err - 1.0f));
              const float gain_max_mult = (16.0f + this->ae_gain_max_idx_) / 16.0f;
              int exp_new = (int) (sens_step / this->ae_gain_mult_ + 0.5f);
              float mult_new = this->ae_gain_mult_;
              if (exp_new > this->ae_exp_max_) {
                exp_new = this->ae_exp_max_;
                mult_new = sens_step / (float) this->ae_exp_max_;
              } else if (exp_new < this->ae_exp_min_) {
                exp_new = this->ae_exp_min_;
                mult_new = sens_step / (float) this->ae_exp_min_;
              }
              if (mult_new < 1.0f) {
                mult_new = 1.0f;
              } else if (mult_new > gain_max_mult) {
                mult_new = gain_max_mult;
              }
              int idx_new = (int) (mult_new * 16.0f + 0.5f) - 16;
              if (idx_new < 0) {
                idx_new = 0;
              } else if (idx_new > this->ae_gain_max_idx_) {
                idx_new = this->ae_gain_max_idx_;
              }

              bool write_ok = true;
              if (exp_new != this->ae_exp_lines_) {
                struct v4l2_ext_controls controls = {};
                struct v4l2_ext_control control[1] = {};
                controls.ctrl_class = V4L2_CID_CAMERA_CLASS;
                controls.count = 1;
                controls.controls = control;
                control[0].id = V4L2_CID_EXPOSURE;
                control[0].value = exp_new;
                if (ioctl(this->video_fd_, VIDIOC_S_EXT_CTRLS, &controls) == 0) {
                  this->ae_exp_lines_ = exp_new;
                } else {
                  write_ok = false;
                }
              }
              if (write_ok && idx_new != this->ae_gain_idx_) {
                struct v4l2_ext_controls controls = {};
                struct v4l2_ext_control control[1] = {};
                controls.ctrl_class = V4L2_CID_CAMERA_CLASS;
                controls.count = 1;
                controls.controls = control;
                control[0].id = V4L2_CID_GAIN;
                control[0].value = idx_new;
                if (ioctl(this->video_fd_, VIDIOC_S_EXT_CTRLS, &controls) == 0) {
                  this->ae_gain_idx_ = idx_new;
                  this->ae_gain_mult_ = (16.0f + idx_new) / 16.0f;
                } else {
                  write_ok = false;
                }
              }
              if (!write_ok) {
                this->ae_regs_ok_ = false;  // permanent: stage 1 retired
                ESP_LOGW(TAG, "Sensor register write failed (errno=%d) - AE falling back to digital gain",
                         errno);
              } else {
                const float sens_after =
                    (float) this->ae_exp_lines_ * this->ae_gain_mult_;
                covered = sens_after / sens_before;
              }
            }

            // Stage 2 - digital gain takes the residual the sensor could not
            // cover (e.g. both registers already at their ceiling). 25% IIR
            // against the residual error.
            const float residual = raw_err / covered;
            if (fabsf(residual - 1.0f) > 0.02f) {
              this->sw_gain_ += 0.25f * (this->sw_gain_ * residual - this->sw_gain_);
              // Applied by the unconditional LUT rebuild on the next frame.
            }
          }

          if (this->frame_count_ % 50 == 0) {
            ESP_LOGI(TAG, "AE: luma %.0f -> target %.0f (exposure %d lines, analog %.1fx, digital %.2fx%s)",
                     mean_g * wb_avg, target, this->ae_exp_lines_, this->ae_gain_mult_,
                     this->sw_gain_, clipped ? ", highlights clipped" : "");
          }
        }
      }

      // Software vertical flip (swap rows top-to-bottom). Skipped while the
      // PPA runs: mirror_y in the scale op replaces it.
      if (this->vertical_flip_ && !via_ppa) {
        uint16_t *row_buf = (uint16_t *) this->flip_row_buf_;
        for (int y = 0; y < this->frame_height_ / 2; y++) {
          uint16_t *top = pixels + y * this->frame_width_;
          uint16_t *bot = pixels + (this->frame_height_ - 1 - y) * this->frame_width_;
          memcpy(row_buf, top, this->frame_width_ * 2);
          memcpy(top, bot, this->frame_width_ * 2);
          memcpy(bot, row_buf, this->frame_width_ * 2);
        }
      }

      // Software horizontal flip (mirror each row). Skipped while the PPA
      // runs: mirror_x in the scale op replaces it.
      if (this->horizontal_flip_ && !via_ppa) {
        for (int y = 0; y < this->frame_height_; y++) {
          uint16_t *row = pixels + y * this->frame_width_;
          for (int x = 0; x < this->frame_width_ / 2; x++) {
            uint16_t tmp = row[x];
            row[x] = row[this->frame_width_ - 1 - x];
            row[this->frame_width_ - 1 - x] = tmp;
          }
        }
      }
    }
    const uint32_t t_proc_end = millis();
    this->last_work_ms_ = t_proc_end - t_proc_start;  // pacing estimate

    if (!needs_image && !streaming) {
      // Nobody wants this frame: the AE/AWB loops already ran on the pixel
      // pass, so skip the encode (48 ms of DMA for nothing) and hand the
      // V4L2 buffer straight back.
      if (!buf_requeued && ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
        ESP_LOGW(TAG, "VIDIOC_QBUF failed");
      }
      this->last_update_ = millis();
      continue;
    }

    // Encode into a free JPEG slot. If every slot is still owned by a slow
    // reader, drop this frame rather than overwrite bytes being transmitted:
    // readers always get complete, untorn JPEGs, and the cadence recovers on
    // the next tick.
    JpegSlot *slot = this->acquire_jpeg_slot_();
    if (slot == nullptr) {
      ESP_LOGD(TAG, "All JPEG slots in flight, dropping frame");
      if (!buf_requeued && ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
        ESP_LOGW(TAG, "VIDIOC_QBUF failed");
      }
      this->last_update_ = millis();
      // Never `return` here: this is a task function - returning would end the
      // task. Pacing resumes on the next iteration (immediately if a
      // single-shot is still pending).
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    // Hardware JPEG encode (DMA): V4L2 buffer in, slot out.
    jpeg_encode_cfg_t enc_cfg = {};
    enc_cfg.src_type = JPEG_ENCODE_IN_FORMAT_RGB565;
    enc_cfg.sub_sample = JPEG_DOWN_SAMPLING_YUV420;
    enc_cfg.image_quality = this->jpeg_quality_;
    enc_cfg.width = out_w;
    enc_cfg.height = out_h;

    uint32_t jpeg_size = 0;
    esp_err_t err = jpeg_encoder_process(this->jpeg_handle_, &enc_cfg,
                                         frame_data, frame_size,
                                         slot->data, slot->cap, &jpeg_size);
    const uint32_t t_enc_end = millis();
    this->last_work_ms_ = t_enc_end - t_proc_start;  // pacing estimate incl. encode

    // Return the V4L2 buffer after encoding (unless the PPA path already
    // returned it right after the scale copy).
    if (!buf_requeued && ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGW(TAG, "VIDIOC_QBUF failed");
    }

    if (err != ESP_OK) {
      ESP_LOGW(TAG, "JPEG encode failed: %s", esp_err_to_name(err));
      // single_requesters_ is deliberately NOT cleared on failure: the
      // requester's snapshot is retried on the next pacing tick.
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    this->last_update_ = millis();

    ESP_LOGD(TAG, "Frame: %ux%u, JPEG: %u bytes", out_w, out_h, (unsigned) jpeg_size);
    if (this->frame_count_ % 50 == 0) {
      ESP_LOGI(TAG, "Pipeline: proc=%lums enc=%lums", (unsigned long) (t_proc_end - t_proc_start),
               (unsigned long) (t_enc_end - t_proc_end));
    }

    if (needs_image || streaming) {
      // Hand the finished frame to loop() for publishing (POD only - see
      // PublishItem). The slot stays reserved because loop() takes its lease
      // copy; if the queue is full the frame is dropped and the single-shot
      // bits stay pending (retried next tick).
      PublishItem item{};
      item.data = slot->data;
      item.length = (size_t) jpeg_size;
      item.requesters = single | stream;
      item.slot_index = (int) (slot - this->jpeg_slots_);
      if (xQueueSend(this->publish_queue_, &item, 0) != pdTRUE) {
        ESP_LOGD(TAG, "Publish queue full, dropping frame");
      } else {
        // Consume exactly the single-shot bits captured at the top of this
        // iteration; bits that arrived meanwhile stay pending.
        portENTER_CRITICAL(&this->requesters_mux_);
        this->single_requesters_ &= ~single;
        portEXIT_CRITICAL(&this->requesters_mux_);
      }
    }
  }
}

P4CSICamera::JpegSlot *P4CSICamera::acquire_jpeg_slot_() {
  for (int k = 0; k < NUM_JPEG_SLOTS; k++) {
    const int i = (this->jpeg_slot_next_ + k) % NUM_JPEG_SLOTS;
    if (this->jpeg_slots_[i].lease.use_count() == 1) {
      this->jpeg_slot_next_ = (i + 1) % NUM_JPEG_SLOTS;
      return &this->jpeg_slots_[i];
    }
  }
  return nullptr;
}

void P4CSICamera::dump_config() {
  ESP_LOGCONFIG(TAG, "ESP32-P4 CSI Camera (OV02C10):");
  ESP_LOGCONFIG(TAG, "  Resolution: %ux%u", this->frame_width_, this->frame_height_);
  ESP_LOGCONFIG(TAG, "  Scale: %u/16 (%s)", this->scale_num_,
                this->ppa_ready_ ? "PPA ready" : "PPA unavailable, fixed at 100%");
  ESP_LOGCONFIG(TAG, "  Data Lanes: %d", this->data_lanes_);
  ESP_LOGCONFIG(TAG, "  Max Update Interval: %u ms", (unsigned) this->max_update_interval_);
  ESP_LOGCONFIG(TAG, "  AE: %s, target %d, lock %s",
                this->ae_regs_ok_ ? "two-stage (live sensor registers + digital residual)"
                                  : "digital gain fallback",
                this->ae_target_, YESNO(this->ae_lock_));
  ESP_LOGCONFIG(TAG, "  Low light: %s (VTS x%d = %d lines)",
                YESNO(this->low_light_), this->low_light_vts_mult_,
                this->low_light_ ? OV02C10_TABLE_VTS * this->low_light_vts_mult_
                                 : (int) OV02C10_TABLE_VTS);
  ESP_LOGCONFIG(TAG, "  WB gains: r=%.2f g=%.2f b=%.2f, awb %s", this->sw_wb_r_, this->sw_wb_g_,
                this->sw_wb_b_, this->sw_awb_ ? "AUTO (gray-world)" : "manual (static)");
  ESP_LOGCONFIG(TAG, "  Initialized: %s", this->initialized_ ? "YES" : "NO");
}

// Camera interface. These run on the API/loop task while the pipeline task
// consumes the requesters, so the byte read-modify-writes are mux-guarded.
// The notify wakes the pipeline task out of its pacing wait so streams start
// and snapshots capture immediately instead of at the next cadence tick.
void P4CSICamera::start_stream(camera::CameraRequester requester) {
  portENTER_CRITICAL(&this->requesters_mux_);
  this->stream_requesters_ |= (1 << (uint8_t)requester);
  portEXIT_CRITICAL(&this->requesters_mux_);
  if (this->pipeline_task_handle_ != nullptr) {
    xTaskNotifyGive(this->pipeline_task_handle_);
  }
}
void P4CSICamera::stop_stream(camera::CameraRequester requester) {
  portENTER_CRITICAL(&this->requesters_mux_);
  this->stream_requesters_ &= ~(1 << (uint8_t)requester);
  portEXIT_CRITICAL(&this->requesters_mux_);
}
void P4CSICamera::request_image(camera::CameraRequester requester) {
  portENTER_CRITICAL(&this->requesters_mux_);
  this->single_requesters_ |= (1 << (uint8_t)requester);
  portEXIT_CRITICAL(&this->requesters_mux_);
  if (this->pipeline_task_handle_ != nullptr) {
    xTaskNotifyGive(this->pipeline_task_handle_);
  }
}
void P4CSICamera::add_listener(camera::CameraListener *listener) {
  this->listeners_.push_back(listener);
}
void P4CSICamera::add_image_callback(
    std::function<void(std::shared_ptr<camera::CameraImage>)> &&callback) {
  this->new_image_callback_.add(std::move(callback));
}
camera::CameraImageReader *P4CSICamera::create_image_reader() {
  return new P4CSICameraImageReader();
}

void P4CSICamera::set_jpeg_quality_runtime(uint8_t quality) {
  this->jpeg_quality_ = quality;
  ESP_LOGI(TAG, "JPEG quality set to %d", quality);
}

void P4CSICamera::set_vertical_flip_runtime(bool flip) {
  this->vertical_flip_ = flip;
  ESP_LOGI(TAG, "Vertical flip set to %s", flip ? "ON" : "OFF");
}

void P4CSICamera::set_horizontal_flip_runtime(bool flip) {
  this->horizontal_flip_ = flip;
  ESP_LOGI(TAG, "Horizontal flip set to %s", flip ? "ON" : "OFF");
}

}  // namespace p4_csi_camera
}  // namespace esphome

#endif  // USE_ESP32_VARIANT_ESP32P4
