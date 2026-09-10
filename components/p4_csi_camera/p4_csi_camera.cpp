#include "p4_csi_camera.h"

#ifdef USE_ESP32_VARIANT_ESP32P4

#include "esphome/core/log.h"
#include "esphome/core/hal.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_video_init.h"
#include "esp_task_wdt.h"
#include "linux/videodev2.h"
#include "driver/jpeg_encode.h"
#include "ov02c10.h"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>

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

static constexpr int NUM_FRAME_BUFFERS = 4;
static constexpr uint16_t SENSOR_WIDTH = 1928;
static constexpr uint16_t SENSOR_HEIGHT = 1092;

P4CSICamera *global_p4_csi_camera = nullptr;  // NOLINT

// ===========================================================================
// P4CSICameraImage
// ===========================================================================

P4CSICameraImage::P4CSICameraImage(P4CameraFrameBuffer *buffer, uint8_t requesters)
    : buffer_(buffer), requesters_(requesters) {}

uint8_t *P4CSICameraImage::get_data_buffer() { return this->buffer_->data; }
size_t P4CSICameraImage::get_data_length() { return this->buffer_->length; }
bool P4CSICameraImage::was_requested_by(camera::CameraRequester requester) const {
  return this->requesters_ & (1 << (uint8_t)requester);
}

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

void P4CSICamera::setup() {
  ESP_LOGI(TAG, "Setting up ESP32-P4 CSI Camera (OV02C10) via esp_video...");
  ESP_LOGI(TAG, "  Data lanes: %d", this->data_lanes_);
  ESP_LOGI(TAG, "  Max update interval: %d ms", this->max_update_interval_);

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
    for (int i = 0; i < 32 && this->video_fd_ < 0; i++) {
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

      ESP_LOGI(TAG, "  %s: driver='%s' card='%s' caps=0x%08x",
               path, cap.driver, cap.card, cap.capabilities);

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

  ESP_LOGI(TAG, "Default format: %dx%d, pixfmt=0x%08x",
           fmt.fmt.pix.width, fmt.fmt.pix.height, fmt.fmt.pix.pixelformat);

  // Log the pixel format as a FourCC string for readability
  char fourcc[5] = {};
  fourcc[0] = (fmt.fmt.pix.pixelformat >> 0) & 0xFF;
  fourcc[1] = (fmt.fmt.pix.pixelformat >> 8) & 0xFF;
  fourcc[2] = (fmt.fmt.pix.pixelformat >> 16) & 0xFF;
  fourcc[3] = (fmt.fmt.pix.pixelformat >> 24) & 0xFF;
  ESP_LOGI(TAG, "Default pixfmt FourCC: '%s'", fourcc);

  // Request RGB565 output format
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
  if (ioctl(this->video_fd_, VIDIOC_S_FMT, &fmt) != 0) {
    ESP_LOGW(TAG, "VIDIOC_S_FMT RGB565 failed, using default format");
  }

  // Re-read format to see what we actually got
  if (ioctl(this->video_fd_, VIDIOC_G_FMT, &fmt) == 0) {
    fourcc[0] = (fmt.fmt.pix.pixelformat >> 0) & 0xFF;
    fourcc[1] = (fmt.fmt.pix.pixelformat >> 8) & 0xFF;
    fourcc[2] = (fmt.fmt.pix.pixelformat >> 16) & 0xFF;
    fourcc[3] = (fmt.fmt.pix.pixelformat >> 24) & 0xFF;
    ESP_LOGI(TAG, "Actual format after S_FMT: %dx%d, pixfmt='%s' (0x%08x)",
             fmt.fmt.pix.width, fmt.fmt.pix.height, fourcc, fmt.fmt.pix.pixelformat);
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

  // Note: Flip/mirror is applied in software during the loop() frame processing.
  // V4L2_CID_VFLIP/HFLIP are not supported by this sensor driver.

  // Note: Auto White Balance is handled by the esp_ipa (Image Processing Algorithm)
  // component via CONFIG_ESP_VIDEO_ENABLE_ISP_PIPELINE_CONTROLLER.
  // No manual V4L2 AWB control needed.

  // Step 7: Init JPEG encoder
  jpeg_encode_engine_cfg_t jpeg_cfg = {};
  jpeg_cfg.timeout_ms = 1000;
  err = jpeg_new_encoder_engine(&jpeg_cfg, &this->jpeg_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "JPEG encoder init failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  // Allocate JPEG output buffer using the JPEG encoder's aligned allocator
  this->jpeg_out_buf_size_ = this->frame_buf_size_;
  jpeg_encode_memory_alloc_cfg_t mem_cfg = {};
  mem_cfg.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
  this->jpeg_out_buf_ = (uint8_t *)jpeg_alloc_encoder_mem(this->jpeg_out_buf_size_, &mem_cfg, &this->jpeg_out_buf_size_);
  if (!this->jpeg_out_buf_) {
    ESP_LOGE(TAG, "Failed to alloc JPEG output buffer");
    this->mark_failed();
    return;
  }

  this->jpeg_buffer_.data = this->jpeg_out_buf_;
  this->jpeg_buffer_.width = this->frame_width_;
  this->jpeg_buffer_.height = this->frame_height_;

  this->initialized_ = true;
  ESP_LOGI(TAG, "Camera initialized successfully! Streaming %dx%d", this->frame_width_, this->frame_height_);
}

void P4CSICamera::loop() {
  if (!this->initialized_) return;

  // Feed watchdog every loop iteration to prevent WDT reset during idle
  esp_task_wdt_reset();

  uint32_t now = millis();
  bool needs_image = this->has_requested_image_();
  bool streaming = this->stream_requesters_ != 0;
  uint32_t interval = streaming ? this->max_update_interval_ : this->idle_update_interval_;

  if (now - this->last_update_ < interval) return;

  // Dequeue a frame
  struct v4l2_buffer buf = {};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;

  if (ioctl(this->video_fd_, VIDIOC_DQBUF, &buf) != 0) {
    if (errno != EAGAIN) {
      ESP_LOGW(TAG, "VIDIOC_DQBUF failed: errno=%d", errno);
    }
    return;
  }

  uint8_t *frame_data = this->frame_buffers_[buf.index];
  size_t frame_size = buf.bytesused > 0 ? buf.bytesused : this->frame_buf_size_;

  // Apply software white balance correction to RGB565 data
  // The ISP demosaic produces green-biased output without AWB.
  // RGB565 layout: RRRR RGGG GGGB BBBB (big-endian: high byte first)
  // On little-endian (ESP32-P4): byte[0] = GGGB BBBB, byte[1] = RRRR RGGG
  {
    uint16_t *pixels = (uint16_t *)frame_data;
    size_t num_pixels = frame_size / 2;

    // White balance correction
    for (size_t i = 0; i < num_pixels; i++) {
      uint16_t px = pixels[i];
      uint32_t r = (px >> 11) & 0x1F;  // 5 bits
      uint32_t g = (px >> 5) & 0x3F;   // 6 bits
      uint32_t b = px & 0x1F;           // 5 bits

      // Boost red and blue to compensate for green Bayer dominance
      // Gains: R=1.3, G=0.9, B=1.3 (gentle correction preserving brightness)
      r = (r * 166) >> 7;  // * 1.30
      g = (g * 115) >> 7;  // * 0.90
      b = (b * 166) >> 7;  // * 1.30

      // Clamp
      if (r > 31) r = 31;
      if (g > 63) g = 63;
      if (b > 31) b = 31;

      pixels[i] = (r << 11) | (g << 5) | b;
    }

    // Software vertical flip (swap rows top-to-bottom)
    if (this->vertical_flip_) {
      uint16_t *row_buf = (uint16_t *)alloca(this->frame_width_ * 2);
      for (int y = 0; y < this->frame_height_ / 2; y++) {
        uint16_t *top = pixels + y * this->frame_width_;
        uint16_t *bot = pixels + (this->frame_height_ - 1 - y) * this->frame_width_;
        memcpy(row_buf, top, this->frame_width_ * 2);
        memcpy(top, bot, this->frame_width_ * 2);
        memcpy(bot, row_buf, this->frame_width_ * 2);
      }
    }

    // Software horizontal flip (mirror each row)
    if (this->horizontal_flip_) {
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

  // Feed the watchdog before heavy encode operation
  esp_task_wdt_reset();

  // Encode directly from the V4L2 buffer (hardware JPEG encoder uses DMA, fast)
  jpeg_encode_cfg_t enc_cfg = {};
  enc_cfg.src_type = JPEG_ENCODE_IN_FORMAT_RGB565;
  enc_cfg.sub_sample = JPEG_DOWN_SAMPLING_YUV420;
  enc_cfg.image_quality = this->jpeg_quality_;
  enc_cfg.width = this->frame_width_;
  enc_cfg.height = this->frame_height_;

  uint32_t jpeg_size = 0;
  esp_err_t err = jpeg_encoder_process(this->jpeg_handle_, &enc_cfg,
                                       frame_data, frame_size,
                                       this->jpeg_out_buf_, this->jpeg_out_buf_size_,
                                       &jpeg_size);

  // Return the buffer after encoding
  if (ioctl(this->video_fd_, VIDIOC_QBUF, &buf) != 0) {
    ESP_LOGW(TAG, "VIDIOC_QBUF failed");
  }

  if (err != ESP_OK) {
    ESP_LOGW(TAG, "JPEG encode failed: %s", esp_err_to_name(err));
    return;
  }

  this->jpeg_buffer_.length = (size_t)jpeg_size;
  this->last_update_ = now;

  ESP_LOGD(TAG, "Frame: %dx%d, JPEG: %d bytes", this->frame_width_, this->frame_height_, jpeg_size);

  if (needs_image || streaming) {
    uint8_t requesters = this->single_requesters_ | this->stream_requesters_;
    this->single_requesters_ = 0;

    auto image = std::make_shared<P4CSICameraImage>(&this->jpeg_buffer_, requesters);
    this->current_image_ = image;
    this->new_image_callback_.call(image);
    for (auto *listener : this->listeners_) {
      listener->on_camera_image(image);
    }
    this->current_image_.reset();
  }
}

void P4CSICamera::dump_config() {
  ESP_LOGCONFIG(TAG, "ESP32-P4 CSI Camera (OV02C10):");
  ESP_LOGCONFIG(TAG, "  Resolution: %dx%d", this->frame_width_, this->frame_height_);
  ESP_LOGCONFIG(TAG, "  Data Lanes: %d", this->data_lanes_);
  ESP_LOGCONFIG(TAG, "  Max Update Interval: %d ms", this->max_update_interval_);
  ESP_LOGCONFIG(TAG, "  Initialized: %s", this->initialized_ ? "YES" : "NO");
}

// Camera interface
void P4CSICamera::start_stream(camera::CameraRequester requester) {
  this->stream_requesters_ |= (1 << (uint8_t)requester);
}
void P4CSICamera::stop_stream(camera::CameraRequester requester) {
  this->stream_requesters_ &= ~(1 << (uint8_t)requester);
}
void P4CSICamera::request_image(camera::CameraRequester requester) {
  this->single_requesters_ |= (1 << (uint8_t)requester);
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
bool P4CSICamera::has_requested_image_() const {
  return this->single_requesters_ != 0;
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
