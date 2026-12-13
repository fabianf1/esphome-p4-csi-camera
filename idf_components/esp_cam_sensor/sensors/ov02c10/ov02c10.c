#include "ov02c10_compat.h"

/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

 #include <string.h>
#include <stdarg.h>
 #include <freertos/FreeRTOS.h>
 #include <freertos/task.h>
 #include "driver/gpio.h"
 #include "esp_err.h"
 #include "esp_log.h"
 
 #include "esp_cam_sensor.h"
 #include "esp_cam_sensor_detect.h"
 #include "ov02c10_settings.h"
 #include "ov02c10.h"
 
 #define OV02C10_IO_MUX_LOCK(mux)
 #define OV02C10_IO_MUX_UNLOCK(mux)
 #define OV02C10_ENABLE_OUT_CLOCK(pin,clk)
 #define OV02C10_DISABLE_OUT_CLOCK(pin)
 
 #define OV02C10_PID         0x5602
 #define OV02C10_SENSOR_NAME "OV02C10"
 /* Real hardware exposure control (register encodings per the upstream
  * Linux driver, drivers/media/i2c/ov02c10.c):
  *   - coarse integration: 16-bit at 0x3501 (high) / 0x3502 (low), in lines
  *   - analog gain: user value 0x10-0xf8 written as val<<4 to 16-bit
  *     0x3508; gain multiplier = val / 16 (0x10 = 1.0x ... 0xf8 = 15.5x)
  * The old "AE target" path (0x3a0f-era OV5640 registers) never existed on
  * this sensor and was removed - see ov02c10_set_exposure(). */
 #define OV02C10_EXP_DEFAULT    (0x46c)  /* matches the format init tables */
 #define OV02C10_EXP_MIN_MARGIN (8)      /* lines kept hidden per frame */
 #define OV02C10_GAIN_MIN_VAL   (0x10)   /* 1.0x */
 #define OV02C10_GAIN_MAX_VAL   (0xf8)   /* 15.5x */
 #define OV02C10_GAIN_MENU_COUNT (OV02C10_GAIN_MAX_VAL - OV02C10_GAIN_MIN_VAL + 1)
 
 #ifndef portTICK_RATE_MS
 #define portTICK_RATE_MS portTICK_PERIOD_MS
 #endif
 #define delay_ms(ms)  vTaskDelay((ms > portTICK_PERIOD_MS ? ms/ portTICK_PERIOD_MS : 1))
 #define OV02C10_SUPPORT_NUM CONFIG_CAMERA_OV02C10_MAX_SUPPORT
 
 static const char *TAG = "ov02c10";

 /* Diagnostics sink. ESP_LOGx from IDF components never reaches the console
  * in ESPHome builds - verified 2026-09-30: ERROR-level strings present in
  * the flashed ELF, zero output (ESPHome silences the IDF log sink at
  * runtime, and sdkconfig CONFIG_LOG_MAXIMUM_LEVEL overrides get dropped by
  * its regeneration). The ESPHome component therefore overrides this weak
  * symbol with a strong definition that routes into ESPHome's own logger;
  * bare-IDF builds fall back to ESP_LOGE here. */
 __attribute__((weak)) void ov02c10_diag_log(const char *fmt, ...)
 {
     char buf[192];
     va_list ap;
     va_start(ap, fmt);
     vsnprintf(buf, sizeof(buf), fmt, ap);
     va_end(ap);
     ESP_LOGE(TAG, "%s", buf);
 }
 
 static const esp_cam_sensor_isp_info_t ov02c10_isp_info[] = {
     {
         .isp_v1_info = {
             .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
             .pclk = 81666700,
             .vts = 1164,
             .hts = 2280,
            .exp_def = 0x46c,
            .gain_def = 0x100,
            .tline_ns = 22222,
            .bayer_type = ESP_CAM_SENSOR_BAYER_GBRG,
        }
    },
    {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = 81666700,
            // .pclk = 88333333,
            .vts = 1164,
            .hts = 2280,
            .exp_def = 0x46c,
            .gain_def = 0x100,
            .tline_ns = 22222,
            .bayer_type = ESP_CAM_SENSOR_BAYER_GBRG,
        }
    },
    {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = 80000000,
            //  .pclk = 81666700,
            .vts = 1164,
            .hts = 2280,
            .exp_def = 0x46c,
            .gain_def = 0x100,
            /* hts / pclk = 2280 / 80 MHz = 28.5 us (the old 22222 did not
             * match this format's timing; only the esp_ipa AGC conversion
             * path consumes it) */
            .tline_ns = 28500,
            .bayer_type = ESP_CAM_SENSOR_BAYER_GBRG,
        }
    },
};

static const esp_cam_sensor_format_t ov02c10_format_info[] = {
    {
         .name = "MIPI_1lane_24Minput_RAW10_1288x728_30fps",
         .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
         .port = ESP_CAM_SENSOR_MIPI_CSI,
         .xclk = 24000000,
         .width = 1288,
         .height = 728,
         .regs = ov02c10_input_24M_MIPI_1lane_raw10_1288x728_30fps,
         .regs_size = ARRAY_SIZE(ov02c10_input_24M_MIPI_1lane_raw10_1288x728_30fps),
         .fps = 30,
         .isp_info = &ov02c10_isp_info[0],
         .mipi_info = {
             .mipi_clk = OV02C10_MIPI_CSI_LINE_RATE_800x640_50FPS,
             .lane_num = 1,
             .line_sync_en = CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE ? true : false,
         },
         .reserved = NULL,
     },
     {
         .name = "MIPI_1lane_24Minput_RAW10_1920x1080_30fps",
         .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
         .port = ESP_CAM_SENSOR_MIPI_CSI,
         .xclk = 24000000,
         .width = 1920,
         .height = 1080,
         .regs = ov02c10_input_24M_MIPI_1lane_raw10_1920x1080_30fps,
         .regs_size = ARRAY_SIZE(ov02c10_input_24M_MIPI_1lane_raw10_1920x1080_30fps),
         .fps = 30,
         .isp_info = &ov02c10_isp_info[1],
         .mipi_info = {
             .mipi_clk = OV02C10_IDI_CLOCK_RATE_1280x960_45FPS,
             .lane_num = 1,
             .line_sync_en = CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE ? true : false,
         },
         .reserved = NULL,
     },
     {
         .name = "MIPI_2lane_24Minput_RAW10_1920x1080_30fps",
         .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
         .port = ESP_CAM_SENSOR_MIPI_CSI,
         .xclk = 24000000,
         .width = 1920,
         .height = 1080,
         .regs = ov02c10_input_24M_MIPI_2lane_raw10_1920x1080_30fps,
         .regs_size = ARRAY_SIZE(ov02c10_input_24M_MIPI_2lane_raw10_1920x1080_30fps),
         .fps = 30,
         .isp_info = &ov02c10_isp_info[2],
         .mipi_info = {
             .mipi_clk = OV02C10_IDI_CLOCK_RATE_1280x960_45FPS,
             .lane_num = 2,
             .line_sync_en = CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE ? true : false,
         },
         .reserved = NULL,
     },
 };
 
 static esp_err_t ov02c10_read(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t *read_buf)
 {
     return esp_sccb_transmit_receive_reg_a16v8(sccb_handle, reg, read_buf);
 }
 
 static esp_err_t ov02c10_write(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t data)
 {
     return esp_sccb_transmit_reg_a16v8(sccb_handle, reg, data);
 }
 
 /* write a array of registers */
 static esp_err_t ov02c10_write_array(esp_sccb_io_handle_t sccb_handle, const ov02c10_reginfo_t *regarray)
 {
     int i = 0;
     esp_err_t ret = ESP_OK;
     while ((ret == ESP_OK) && regarray[i].reg != OV02C10_REG_END) {
         if (regarray[i].reg != OV02C10_REG_DELAY) {
             ret = ov02c10_write(sccb_handle, regarray[i].reg, regarray[i].val);
         } else {
             delay_ms(regarray[i].val);
         }
         i++;
     }
     ESP_LOGD(TAG, "count=%d", i);
     return ret;
 }
 
 static esp_err_t ov02c10_set_reg_bits(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t offset, uint8_t length, uint8_t value)
 {
     esp_err_t ret = ESP_OK;
     uint8_t reg_data = 0;
 
     ret = ov02c10_read(sccb_handle, reg, &reg_data);
     if (ret != ESP_OK) {
         return ret;
     }
     uint8_t mask = ((1 << length) - 1) << offset;
     value = (reg_data & ~mask) | ((value << offset) & mask);
     ret = ov02c10_write(sccb_handle, reg, value);
     return ret;
 }
 
 static esp_err_t ov02c10_set_test_pattern(esp_cam_sensor_device_t *dev, int enable)
 {
     ESP_LOGI(TAG,"test color = %d",enable);
     return ov02c10_set_reg_bits(dev->sccb_handle, 0x4503, 7, 1, enable ? 0x01 : 0x00);
 }
 
 static esp_err_t ov02c10_hw_reset(esp_cam_sensor_device_t *dev)
 {
     if (dev->reset_pin >= 0) {
         gpio_set_level(dev->reset_pin, 0);
         delay_ms(10);
         gpio_set_level(dev->reset_pin, 1);
         delay_ms(10);
     }
     return 0;
 }
 
 static esp_err_t ov02c10_soft_reset(esp_cam_sensor_device_t *dev)
 {
     esp_err_t ret = ov02c10_set_reg_bits(dev->sccb_handle, 0x0103, 0, 1, 0x01);
     delay_ms(5);
     return ret;
 }
 
 static esp_err_t ov02c10_get_sensor_id(esp_cam_sensor_device_t *dev, esp_cam_sensor_id_t *id)
 {
     uint8_t pid_h, pid_l;
     esp_err_t ret = ov02c10_read(dev->sccb_handle, OV02C10_REG_SENSOR_ID_H, &pid_h);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read pid_h failed");
 
     ret = ov02c10_read(dev->sccb_handle, OV02C10_REG_SENSOR_ID_L, &pid_l);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read pid_l failed");
 
     uint16_t pid = (pid_h << 8) | pid_l;
     if (pid) {
         id->pid = pid;
         /* Third ID byte (0x300c): mainline Linux expects 0x560243, i.e. rev
          * 0x43. A different revision byte would mean the register map may
          * differ from every public driver - worth knowing before trusting
          * any 0x35xx write. */
         uint8_t rev = 0;
         if (ov02c10_read(dev->sccb_handle, 0x300c, &rev) == ESP_OK) {
             ov02c10_diag_log("OV02C10 id 0x%04x rev 0x%02x (mainline Linux expects 0x43)",
                      (unsigned)pid, (unsigned)rev);
         }
     }
     return ret;
 }

/* AE-register readback diagnostics, routed through ov02c10_diag_log (the
 * only channel that reaches the ESPHome console). Registers are proven live
 * on this part (2026-09-30: closed-loop convergence, clean readbacks, rev
 * 0x43); these dumps remain as a silent watchdog - they only speak at
 * stream toggles (repeats mean stream churn; table defaults exposure
 * 0x046c / analog 0x0800 mean our writes were wiped) and on any drift. */
static void ov02c10_log_ae_regs(esp_cam_sensor_device_t *dev, const char *when)
{
    uint8_t exp_h = 0, exp_l = 0, again_h = 0, again_l = 0;
    uint8_t dgain_h = 0, dgain_m = 0, dgain_l = 0;
    uint8_t vts_h = 0, vts_l = 0;
    esp_err_t ret = ov02c10_read(dev->sccb_handle, 0x3501, &exp_h);
    ret |= ov02c10_read(dev->sccb_handle, 0x3502, &exp_l);
    ret |= ov02c10_read(dev->sccb_handle, 0x3508, &again_h);
    ret |= ov02c10_read(dev->sccb_handle, 0x3509, &again_l);
    ret |= ov02c10_read(dev->sccb_handle, 0x350a, &dgain_h);
    ret |= ov02c10_read(dev->sccb_handle, 0x350b, &dgain_m);
    ret |= ov02c10_read(dev->sccb_handle, 0x350c, &dgain_l);
    ret |= ov02c10_read(dev->sccb_handle, 0x380e, &vts_h);
    ret |= ov02c10_read(dev->sccb_handle, 0x380f, &vts_l);
    if (ret == ESP_OK) {
        ov02c10_diag_log("AE regs %s: exposure 0x%02x%02x, analog 0x%02x%02x, digital 0x%02x%02x%02x, vts 0x%02x%02x",
                 when, (unsigned)exp_h, (unsigned)exp_l,
                 (unsigned)again_h, (unsigned)again_l,
                 (unsigned)dgain_h, (unsigned)dgain_m, (unsigned)dgain_l,
                 (unsigned)vts_h, (unsigned)vts_l);
    } else {
        ov02c10_diag_log("AE regs %s: readback failed", when);
    }
}
 
/* Low-light mode support: runtime VTS override. The format tables are const
 * (rodata), so the runtime frame length lives here; 0 = use the table value.
 * Raising VTS (0x380e/f) lengthens the frame and with it the maximum
 * exposure (VTS - margin) - the same lever the mainline Linux driver
 * exposes as V4L2_CID_VBLANK. set_format rewrites the whole register table
 * (including VTS), so set_stream(1) re-asserts the override. */
static uint16_t ov02c10_runtime_vts = 0;

static uint16_t ov02c10_table_vts(esp_cam_sensor_device_t *dev)
{
    if (dev->cur_format != NULL && dev->cur_format->isp_info != NULL) {
        return (uint16_t) dev->cur_format->isp_info->isp_v1_info.vts;
    }
    return 1164;
}

static uint16_t ov02c10_effective_vts(esp_cam_sensor_device_t *dev)
{
    return ov02c10_runtime_vts ? ov02c10_runtime_vts : ov02c10_table_vts(dev);
}

static esp_err_t ov02c10_write_vts(esp_cam_sensor_device_t *dev, uint16_t vts)
{
    esp_err_t ret = ov02c10_write(dev->sccb_handle, 0x380e, (uint8_t)(vts >> 8));
    ret |= ov02c10_write(dev->sccb_handle, 0x380f, (uint8_t)(vts & 0xff));
    uint8_t rb_h = 0, rb_l = 0;
    if (ret == ESP_OK &&
        ov02c10_read(dev->sccb_handle, 0x380e, &rb_h) == ESP_OK &&
        ov02c10_read(dev->sccb_handle, 0x380f, &rb_l) == ESP_OK &&
        (uint16_t)(((uint16_t)rb_h << 8) | rb_l) != vts) {
        ov02c10_diag_log("vts write 0x%04x read back 0x%02x%02x",
                         (unsigned)vts, (unsigned)rb_h, (unsigned)rb_l);
    }
    return ret;
}

 static esp_err_t ov02c10_set_stream(esp_cam_sensor_device_t *dev, int enable)
 {
     esp_err_t ret;
     uint8_t val = OV02C10_MIPI_CTRL00_BUS_IDLE;
     if (enable) {
 #if CSI2_NONCONTINUOUS_CLOCK
         val |= OV02C10_MIPI_CTRL00_CLOCK_LANE_GATE | OV02C10_MIPI_CTRL00_LINE_SYNC_ENABLE;
 #endif
     } else {
         val |= OV02C10_MIPI_CTRL00_CLOCK_LANE_GATE | OV02C10_MIPI_CTRL00_CLOCK_LANE_DISABLE;
     }

     ret = ov02c10_write(dev->sccb_handle, 0x4800, CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE ? 0x64 : 0x00);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write pad out failed");

 #if CONFIG_CAMERA_OV02C10_ISP_AF_ENABLE
     ret = ov02c10_write(dev->sccb_handle, 0x3002, enable ? 0x01 : 0x00);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write pad out failed");

     ret = ov02c10_write(dev->sccb_handle, 0x3010, enable ? 0x01 : 0x00);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write pad out failed");

     ret = ov02c10_write(dev->sccb_handle, 0x300D, enable ? 0x01 : 0x00);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write pad out failed");
 #endif

     if (enable && ov02c10_runtime_vts && ov02c10_runtime_vts != ov02c10_table_vts(dev)) {
         ret = ov02c10_write_vts(dev, ov02c10_runtime_vts);
         ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write vts failed");
     }

     ret = ov02c10_write(dev->sccb_handle, 0x0100, enable ? 0x01 : 0x00);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write pad out failed");

     dev->stream_status = enable;

     /* Table defaults are exposure 0x046c / analog 0x0800 (8x); a dump that
      * repeats at times other than bring-up means the stream is being
      * toggled, and values back at defaults mean our writes were wiped. */
     ov02c10_log_ae_regs(dev, enable ? "after stream-on" : "after stream-off");
 
     ESP_LOGD(TAG, "Stream=%d", enable);
     return ret;
 }
 
 static esp_err_t ov02c10_set_mirror(esp_cam_sensor_device_t *dev, int enable)
 {
     return ov02c10_set_reg_bits(dev->sccb_handle, 0x3821, 1, 1, enable ? 0x01 : 0x00);
 }
 
 static esp_err_t ov02c10_set_vflip(esp_cam_sensor_device_t *dev, int enable)
 {
     return ov02c10_set_reg_bits(dev->sccb_handle, 0x3820, 1, 1, enable ? 0x01 : 0x00);
 }
 
/* Last values this driver wrote, for drift detection. 0xffff = never. */
static uint16_t ov02c10_last_exp_written = 0xffff;
static uint16_t ov02c10_last_gain_written = 0xffff;

static esp_err_t ov02c10_set_exposure(esp_cam_sensor_device_t *dev, int lines)
{
    /* Coarse integration: 16-bit register at 0x3501 (high) / 0x3502 (low),
     * unit = lines. esp_video's ISP pipeline converts the esp_ipa AGC's
     * exposure time to lines using tline_ns from our isp_info and clamps
     * to the range advertised in query_para_desc. */
    esp_err_t ret = ESP_OK;

    if (lines < 0) {
        lines = 0;
    }
    uint8_t exp_h = (uint8_t)(lines >> 8);
    uint8_t exp_l = (uint8_t)(lines & 0xff);

    /* Diagnostic: if the register no longer holds what we last wrote, some
     * other agent rewrote it since. That would explain ACKed-but-inert
     * writes without invoking a silicon quirk at all. */
    uint8_t cur_h = 0, cur_l = 0;
    if (ov02c10_last_exp_written != 0xffff &&
        ov02c10_read(dev->sccb_handle, 0x3501, &cur_h) == ESP_OK &&
        ov02c10_read(dev->sccb_handle, 0x3502, &cur_l) == ESP_OK) {
        uint16_t cur = ((uint16_t)cur_h << 8) | cur_l;
        if (cur != ov02c10_last_exp_written) {
            ov02c10_diag_log("exposure drifted: wrote 0x%04x, reads 0x%04x - something rewrites it",
                     (unsigned)ov02c10_last_exp_written, (unsigned)cur);
        }
    }

    ret |= ov02c10_write(dev->sccb_handle, 0x3501, exp_h);
    ret |= ov02c10_write(dev->sccb_handle, 0x3502, exp_l);

    if (ov02c10_read(dev->sccb_handle, 0x3501, &cur_h) == ESP_OK &&
        ov02c10_read(dev->sccb_handle, 0x3502, &cur_l) == ESP_OK) {
        if (cur_h != exp_h || cur_l != exp_l) {
            ov02c10_diag_log("exposure write 0x%02x%02x read back 0x%02x%02x",
                     (unsigned)exp_h, (unsigned)exp_l, (unsigned)cur_h, (unsigned)cur_l);
        }
        ov02c10_last_exp_written = ((uint16_t)cur_h << 8) | cur_l;
    }

    return ret;
}

 /* Analog gain: the menu INDEX arrives here (esp_video maps ENUMERATION
  * param descs to V4L2 integer menus and passes the index back). Index i
  * corresponds to user gain value (0x10 + i), written as val<<4 into the
  * 16-bit register at 0x3508; multiplier = (0x10 + i) / 16. */
 static esp_err_t ov02c10_set_gain(esp_cam_sensor_device_t *dev, int index)
 {
     esp_err_t ret = ESP_OK;
     int val = OV02C10_GAIN_MIN_VAL + index;
     uint16_t reg16 = (uint16_t)(val << 4);
     uint8_t again_h = (uint8_t)(reg16 >> 8);
     uint8_t again_l = (uint8_t)(reg16 & 0xff);

     /* Same drift/readback diagnostics as the exposure setter. */
     uint8_t cur_h = 0, cur_l = 0;
     if (ov02c10_last_gain_written != 0xffff &&
         ov02c10_read(dev->sccb_handle, 0x3508, &cur_h) == ESP_OK &&
         ov02c10_read(dev->sccb_handle, 0x3509, &cur_l) == ESP_OK) {
         uint16_t cur = ((uint16_t)cur_h << 8) | cur_l;
         if (cur != ov02c10_last_gain_written) {
             ov02c10_diag_log("analog gain drifted: wrote 0x%04x, reads 0x%04x - something rewrites it",
                      (unsigned)ov02c10_last_gain_written, (unsigned)cur);
         }
     }

     ret |= ov02c10_write(dev->sccb_handle, 0x3508, again_h);
     ret |= ov02c10_write(dev->sccb_handle, 0x3509, again_l);

     if (ov02c10_read(dev->sccb_handle, 0x3508, &cur_h) == ESP_OK &&
         ov02c10_read(dev->sccb_handle, 0x3509, &cur_l) == ESP_OK) {
         if (cur_h != again_h || cur_l != again_l) {
             ov02c10_diag_log("analog gain write 0x%02x%02x read back 0x%02x%02x",
                      (unsigned)again_h, (unsigned)again_l, (unsigned)cur_h, (unsigned)cur_l);
         }
         ov02c10_last_gain_written = ((uint16_t)cur_h << 8) | cur_l;
     }

     return ret;
 }

 /* Gain menu values as seen by esp_video's pipeline: it searches this
  * table (by ratio against the first entry = 1.0x) for the esp_ipa AGC's
  * requested gain. Entry i = (0x10 + i) << 4, i.e. the raw 16-bit register
  * value; menu value / 256 = the gain multiplier. Monotonically increasing,
  * as the binary search requires. */
 static const uint32_t ov02c10_gain_menu[OV02C10_GAIN_MENU_COUNT] = {
     256, 272, 288, 304, 320, 336, 352, 368, 384, 400, 416, 432,
     448, 464, 480, 496, 512, 528, 544, 560, 576, 592, 608, 624,
     640, 656, 672, 688, 704, 720, 736, 752, 768, 784, 800, 816,
     832, 848, 864, 880, 896, 912, 928, 944, 960, 976, 992, 1008,
     1024, 1040, 1056, 1072, 1088, 1104, 1120, 1136, 1152, 1168, 1184, 1200,
     1216, 1232, 1248, 1264, 1280, 1296, 1312, 1328, 1344, 1360, 1376, 1392,
     1408, 1424, 1440, 1456, 1472, 1488, 1504, 1520, 1536, 1552, 1568, 1584,
     1600, 1616, 1632, 1648, 1664, 1680, 1696, 1712, 1728, 1744, 1760, 1776,
     1792, 1808, 1824, 1840, 1856, 1872, 1888, 1904, 1920, 1936, 1952, 1968,
     1984, 2000, 2016, 2032, 2048, 2064, 2080, 2096, 2112, 2128, 2144, 2160,
     2176, 2192, 2208, 2224, 2240, 2256, 2272, 2288, 2304, 2320, 2336, 2352,
     2368, 2384, 2400, 2416, 2432, 2448, 2464, 2480, 2496, 2512, 2528, 2544,
     2560, 2576, 2592, 2608, 2624, 2640, 2656, 2672, 2688, 2704, 2720, 2736,
     2752, 2768, 2784, 2800, 2816, 2832, 2848, 2864, 2880, 2896, 2912, 2928,
     2944, 2960, 2976, 2992, 3008, 3024, 3040, 3056, 3072, 3088, 3104, 3120,
     3136, 3152, 3168, 3184, 3200, 3216, 3232, 3248, 3264, 3280, 3296, 3312,
     3328, 3344, 3360, 3376, 3392, 3408, 3424, 3440, 3456, 3472, 3488, 3504,
     3520, 3536, 3552, 3568, 3584, 3600, 3616, 3632, 3648, 3664, 3680, 3696,
     3712, 3728, 3744, 3760, 3776, 3792, 3808, 3824, 3840, 3856, 3872, 3888,
     3904, 3920, 3936, 3952, 3968
 };
 
 static esp_err_t ov02c10_query_para_desc(esp_cam_sensor_device_t *dev, esp_cam_sensor_param_desc_t *qdesc)
 {
     esp_err_t ret = ESP_OK;
     switch (qdesc->id) {
     case ESP_CAM_SENSOR_VFLIP:
     case ESP_CAM_SENSOR_HMIRROR:
         qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
         qdesc->number.minimum = 0;
         qdesc->number.maximum = 1;
         qdesc->number.step = 1;
         qdesc->default_value = 0;
         break;
    case ESP_CAM_SENSOR_EXPOSURE_VAL:
        /* Real integration time in lines (16-bit 0x3501/0x3502). Bound the
         * long side by the EFFECTIVE VTS (table value, or the low-light
         * runtime override) minus the margin, so exposure never overlaps
         * the next frame's readout. esp_video enforces this range on every
         * V4L2 write. */
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = OV02C10_EXP_MIN_MARGIN;
        qdesc->number.maximum = ov02c10_effective_vts(dev) - OV02C10_EXP_MIN_MARGIN;
        qdesc->number.step = 1;
        qdesc->default_value = OV02C10_EXP_DEFAULT;
        break;
    case ESP_CAM_SENSOR_VTS_VAL:
        /* Frame length in lines (0x380e/f). Never below the format table's
         * value - shorter frames would break the readout timing. Upper
         * bound matches the register width (mainline Linux uses the same
         * VTS_MAX). */
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = ov02c10_table_vts(dev);
        qdesc->number.maximum = 0xffff;
        qdesc->number.step = 1;
        qdesc->default_value = ov02c10_table_vts(dev);
        break;
    case ESP_CAM_SENSOR_GAIN:
        /* Analog gain as an integer menu: index i -> user value 0x10+i
         * (multiplier (0x10+i)/16), values in ov02c10_gain_menu. esp_video
         * maps this to a V4L2 integer menu and hands the index back to
         * set_para_value. */
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_ENUMERATION;
        qdesc->enumeration.count = OV02C10_GAIN_MENU_COUNT;
        qdesc->enumeration.elements = ov02c10_gain_menu;
        qdesc->default_value = 0;  /* 1.0x */
        break;
     default: {
         ESP_LOGI(TAG, "id=%"PRIx32" is not supported", qdesc->id);
         ret = ESP_ERR_INVALID_ARG;
         break;
     }
     }
     return ret;
 }
 
 static esp_err_t ov02c10_get_para_value(esp_cam_sensor_device_t *dev, uint32_t id, void *arg, size_t size)
 {
     return ESP_ERR_NOT_SUPPORTED;
 }
 
 static esp_err_t ov02c10_set_para_value(esp_cam_sensor_device_t *dev, uint32_t id, const void *arg, size_t size)
 {
     esp_err_t ret = ESP_OK;
 
     switch (id) {
     case ESP_CAM_SENSOR_VFLIP: {
         int *value = (int *)arg;
 
         ret = ov02c10_set_vflip(dev, *value);
         break;
     }
     case ESP_CAM_SENSOR_HMIRROR: {
         int *value = (int *)arg;
 
         ret = ov02c10_set_mirror(dev, *value);
         break;
     }
     case ESP_CAM_SENSOR_EXPOSURE_VAL: {
         int *value = (int *)arg;

         ret = ov02c10_set_exposure(dev, *value);
         break;
     }
     case ESP_CAM_SENSOR_VTS_VAL: {
         int *value = (int *)arg;
         uint16_t vts = (uint16_t) *value;

         /* Caller (esp_video) range-checks against query_para_desc, but the
          * table VTS is the floor regardless. When VTS shrinks, exposure
          * must not be left above the new frame length - clamp the register
          * first (the ESPHome side also sequences this; here it is a safety
          * net for any caller). */
         if (vts < ov02c10_table_vts(dev)) {
             ret = ESP_ERR_INVALID_ARG;
             break;
         }
         uint16_t new_max = (uint16_t)(vts - OV02C10_EXP_MIN_MARGIN);
         uint8_t cur_h = 0, cur_l = 0;
         if (ov02c10_read(dev->sccb_handle, 0x3501, &cur_h) == ESP_OK &&
             ov02c10_read(dev->sccb_handle, 0x3502, &cur_l) == ESP_OK) {
             uint16_t cur = (uint16_t)(((uint16_t)cur_h << 8) | cur_l);
             if (cur > new_max) {
                 ov02c10_write(dev->sccb_handle, 0x3501, (uint8_t)(new_max >> 8));
                 ov02c10_write(dev->sccb_handle, 0x3502, (uint8_t)(new_max & 0xff));
                 ov02c10_last_exp_written = new_max;  /* keep drift check quiet */
                 ov02c10_diag_log("vts shrink: exposure clamped 0x%04x -> 0x%04x",
                                  (unsigned)cur, (unsigned)new_max);
             }
         }
         if (vts == ov02c10_table_vts(dev)) {
             ov02c10_runtime_vts = 0;  /* back to the table value */
         } else {
             ov02c10_runtime_vts = vts;
         }
         ret = ov02c10_write_vts(dev, ov02c10_effective_vts(dev));
         if (ret == ESP_OK) {
             ov02c10_diag_log("vts set to 0x%04x (max exposure %u lines)",
                              (unsigned)ov02c10_effective_vts(dev),
                              (unsigned)(ov02c10_effective_vts(dev) - OV02C10_EXP_MIN_MARGIN));
         }
         break;
     }
     case ESP_CAM_SENSOR_GAIN: {
         int *value = (int *)arg;

         ret = ov02c10_set_gain(dev, *value);
         break;
     }
     default: {
         ESP_LOGE(TAG, "set id=%" PRIx32 " is not supported", id);
         ret = ESP_ERR_INVALID_ARG;
         break;
     }
     }
 
     return ret;
 }
 
 static esp_err_t ov02c10_query_support_formats(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_array_t *formats)
 {
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, formats);
 
     formats->count = ARRAY_SIZE(ov02c10_format_info);
     formats->format_array = &ov02c10_format_info[0];
     return ESP_OK;
 }
 
 static esp_err_t ov02c10_query_support_capability(esp_cam_sensor_device_t *dev, esp_cam_sensor_capability_t *sensor_cap)
 {
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, sensor_cap);
 
     sensor_cap->fmt_raw = 1;
     return ESP_OK;
 }
 
 static int ov02c10_get_sysclk(esp_cam_sensor_device_t *dev)
 {
     /* calculate sysclk */
     int xvclk = dev->cur_format->xclk / 10000;
     int sysclk = 0;
     uint8_t temp1, temp2;
     int pre_div02x, div_cnt7b, sdiv0, pll_rdiv, bit_div2x, sclk_div, VCO;
     const int pre_div02x_map[] = {2, 2, 4, 6, 8, 3, 12, 5, 16, 2, 2, 2, 2, 2, 2, 2};
     const int sdiv0_map[] = {16, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
     const int pll_rdiv_map[] = {1, 2};
     const int bit_div2x_map[] = {2, 2, 2, 2, 2, 2, 2, 2, 4, 2, 5, 2, 2, 2, 2, 2};
     const int sclk_div_map[] = {1, 2, 4, 1};
 
     ov02c10_read(dev->sccb_handle, 0x3037, &temp1);
     temp2 = temp1 & 0x0f;
     pre_div02x = pre_div02x_map[temp2];
     temp2 = (temp1 >> 4) & 0x01;
     pll_rdiv = pll_rdiv_map[temp2];
     ov02c10_read(dev->sccb_handle, 0x3036, &temp1);
 
     div_cnt7b = temp1;
 
     VCO = xvclk * 2 / pre_div02x * div_cnt7b;
     ov02c10_read(dev->sccb_handle, 0x3035, &temp1);
     temp2 = temp1 >> 4;
     sdiv0 = sdiv0_map[temp2];
     ov02c10_read(dev->sccb_handle, 0x3034, &temp1);
     temp2 = temp1 & 0x0f;
     bit_div2x = bit_div2x_map[temp2];
     ov02c10_read(dev->sccb_handle, 0x3106, &temp1);
     temp2 = (temp1 >> 2) & 0x03;
     sclk_div = sclk_div_map[temp2];
     sysclk = VCO * 2 / sdiv0 / pll_rdiv / bit_div2x / sclk_div;
     return sysclk;
 }
 
 static int ov02c10_get_hts(esp_cam_sensor_device_t *dev)
 {
     /* read HTS from register settings */
     int hts = 0;
     uint8_t temp1, temp2;
 
     ov02c10_read(dev->sccb_handle, 0x380c, &temp1);
     ov02c10_read(dev->sccb_handle, 0x380d, &temp2);
     hts = (temp1 << 8) + temp2;
     ESP_LOGI(TAG,"hts = 0x%x",hts);
     return hts;
 }
 
 static int ov02c10_get_vts(esp_cam_sensor_device_t *dev)
 {
     /* read VTS from register settings */
     int vts = 0;
     uint8_t temp1, temp2;
 
     /* total vertical size[15:8] high byte */
     ov02c10_read(dev->sccb_handle, 0x380e, &temp1);
     ov02c10_read(dev->sccb_handle, 0x380f, &temp2);
 
     vts = (temp1 << 8) + temp2;
     ESP_LOGI(TAG,"vts = 0x%x",vts);
     return vts;
 }
 
 static int ov02c10_get_light_freq(esp_cam_sensor_device_t *dev)
 {
     /* get banding filter value */
     uint8_t temp, temp1;
     int light_freq = 0;
 
     ov02c10_read(dev->sccb_handle, 0x3c01, &temp);
 
     if (temp & 0x80) {
         /* manual */
         ov02c10_read(dev->sccb_handle, 0x3c00, &temp1);
         if (temp1 & 0x04) {
             /* 50Hz */
             light_freq = 50;
         } else {
             /* 60Hz */
             light_freq = 60;
         }
     } else {
         /* auto */
         ov02c10_read(dev->sccb_handle, 0x3c0c, &temp1);
         if (temp1 & 0x01) {
             /* 50Hz */
             light_freq = 50;
         } else {
             light_freq = 60;
         }
     }
     return light_freq;
 }
 
 static esp_err_t ov02c10_set_bandingfilter(esp_cam_sensor_device_t *dev)
 {
     esp_err_t ret = ESP_OK;
     int prev_sysclk, prev_VTS, prev_HTS;
     int band_step60, max_band60, band_step50, max_band50;
 
     /* read preview PCLK */
     prev_sysclk = ov02c10_get_sysclk(dev);
     /* read preview HTS */
     prev_HTS = ov02c10_get_hts(dev);
 
     /* read preview VTS */
     prev_VTS = ov02c10_get_vts(dev);
 
     /* calculate banding filter */
     /* 60Hz */
     band_step60 = prev_sysclk * 100 / prev_HTS * 100 / 120;
     ret = ov02c10_write(dev->sccb_handle, 0x3a0a, (uint8_t)(band_step60 >> 8));
     ret |= ov02c10_write(dev->sccb_handle, 0x3a0b, (uint8_t)(band_step60 & 0xff));
 
     max_band60 = (int)((prev_VTS - 4) / band_step60);
     ret |= ov02c10_write(dev->sccb_handle, 0x3a0d, (uint8_t)max_band60);
 
     /* 50Hz */
     band_step50 = prev_sysclk * 100 / prev_HTS;
     ret |= ov02c10_write(dev->sccb_handle, 0x3a08, (uint8_t)(band_step50 >> 8));
     ret |= ov02c10_write(dev->sccb_handle, 0x3a09, (uint8_t)(band_step50 & 0xff));
 
     max_band50 = (int)((prev_VTS - 4) / band_step50);
     ret |= ov02c10_write(dev->sccb_handle, 0x3a0e, (uint8_t)max_band50);
     return ret;
 }
 
 static esp_err_t ov02c10_set_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
 {
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
 
     esp_err_t ret = ESP_OK;
     /* Depending on the interface type, an available configuration is automatically loaded.
     You can set the output format of the sensor without using query_format().*/
     if (format == NULL) {
         if (dev->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
             format = &ov02c10_format_info[CONFIG_CAMERA_OV02C10_MIPI_IF_FORMAT_INDEX_DAFAULT];
         } else {
             ESP_LOGE(TAG, "Not support DVP port");
         }
     }
     // reset
     ret = ov02c10_write_array(dev->sccb_handle, ov02c10_mipi_reset_regs);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write reset regs failed");
     // write format related regs
     ret = ov02c10_write_array(dev->sccb_handle, (const ov02c10_reginfo_t *)format->regs);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write fmt regs failed");
 
     ret = ov02c10_set_exposure(dev, OV02C10_EXP_DEFAULT);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "set exposure failed");
     ov02c10_set_bandingfilter(dev);
 
     // stop stream default
     ret = ov02c10_set_stream(dev, 0);
     ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write stream regs failed");
     ESP_LOGD(TAG, "light freq=0x%x", ov02c10_get_light_freq(dev));
 
     dev->cur_format = format;
 
     return ret;
 }
 
 static esp_err_t ov02c10_get_format(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_t *format)
 {
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, format);
 
     esp_err_t ret = ESP_FAIL;
 
     if (dev->cur_format != NULL) {
         memcpy(format, dev->cur_format, sizeof(esp_cam_sensor_format_t));
         ret = ESP_OK;
     }
     return ret;
 }
 
 static esp_err_t ov02c10_priv_ioctl(esp_cam_sensor_device_t *dev, uint32_t cmd, void *arg)
 {
     ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
 
     esp_err_t ret = ESP_FAIL;
     uint8_t regval;
     esp_cam_sensor_reg_val_t *sensor_reg;
     OV02C10_IO_MUX_LOCK(mux);
     switch (cmd) {
     case ESP_CAM_SENSOR_IOC_HW_RESET:
         ret = ov02c10_hw_reset(dev);
         break;
     case ESP_CAM_SENSOR_IOC_SW_RESET:
         ret = ov02c10_soft_reset(dev);
         break;
     case ESP_CAM_SENSOR_IOC_S_REG:
         sensor_reg = (esp_cam_sensor_reg_val_t *)arg;
         ret = ov02c10_write(dev->sccb_handle, sensor_reg->regaddr, sensor_reg->value);
         break;
     case ESP_CAM_SENSOR_IOC_S_STREAM:
         // ret = ov02c10_set_test_pattern(dev, *(int *)arg);
         ret = ov02c10_set_stream(dev, *(int *)arg);
         
         break;
     case ESP_CAM_SENSOR_IOC_S_TEST_PATTERN:
         ret = ov02c10_set_test_pattern(dev, *(int *)arg);
         break;
     case ESP_CAM_SENSOR_IOC_G_REG:
         sensor_reg = (esp_cam_sensor_reg_val_t *)arg;
         ret = ov02c10_read(dev->sccb_handle, sensor_reg->regaddr, &regval);
         if (ret == ESP_OK) {
             sensor_reg->value = regval;
         }
         break;
     case ESP_CAM_SENSOR_IOC_G_CHIP_ID:
         ret = ov02c10_get_sensor_id(dev, arg);
         break;
     default:
         ret = ESP_ERR_INVALID_ARG;
         break;
     }
     OV02C10_IO_MUX_UNLOCK(mux);
     return ret;
 }
 
 static esp_err_t ov02c10_power_on(esp_cam_sensor_device_t *dev)
 {
     esp_err_t ret = ESP_OK;
 
     if (dev->xclk_pin >= 0) {
         OV02C10_ENABLE_OUT_CLOCK(dev->xclk_pin, dev->xclk_freq_hz);
     }
 
     if (dev->pwdn_pin >= 0) {
         gpio_config_t conf = { 0 };
         conf.pin_bit_mask = 1LL << dev->pwdn_pin;
         conf.mode = GPIO_MODE_OUTPUT;
         ret = gpio_config(&conf);
         ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "pwdn pin config failed");
 
         // carefully, logic is inverted compared to reset pin
         gpio_set_level(dev->pwdn_pin, 1);
         delay_ms(10);
         gpio_set_level(dev->pwdn_pin, 0);
         delay_ms(10);
     }
 
     if (dev->reset_pin >= 0) {
         gpio_config_t conf = { 0 };
         conf.pin_bit_mask = 1LL << dev->reset_pin;
         conf.mode = GPIO_MODE_OUTPUT;
         ret = gpio_config(&conf);
         ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "reset pin config failed");
 
         gpio_set_level(dev->reset_pin, 0);
         delay_ms(10);
         gpio_set_level(dev->reset_pin, 1);
         delay_ms(10);
     }
 
     return ret;
 }
 
 static esp_err_t ov02c10_power_off(esp_cam_sensor_device_t *dev)
 {
     esp_err_t ret = ESP_OK;
 
     if (dev->xclk_pin >= 0) {
         OV02C10_DISABLE_OUT_CLOCK(dev->xclk_pin);
     }
 
     if (dev->pwdn_pin >= 0) {
         gpio_set_level(dev->pwdn_pin, 0);
         delay_ms(10);
         gpio_set_level(dev->pwdn_pin, 1);
         delay_ms(10);
     }
 
     if (dev->reset_pin >= 0) {
         gpio_set_level(dev->reset_pin, 1);
         delay_ms(10);
         gpio_set_level(dev->reset_pin, 0);
         delay_ms(10);
     }
 
     return ret;
 }
 
 static esp_err_t ov02c10_delete(esp_cam_sensor_device_t *dev)
 {
     ESP_LOGD(TAG, "del ov02c10 (%p)", dev);
     if (dev) {
         free(dev);
         dev = NULL;
     }
 
     return ESP_OK;
 }
 
 static const esp_cam_sensor_ops_t ov02c10_ops = {
     .query_para_desc = ov02c10_query_para_desc,
     .get_para_value = ov02c10_get_para_value,
     .set_para_value = ov02c10_set_para_value,
     .query_support_formats = ov02c10_query_support_formats,
     .query_support_capability = ov02c10_query_support_capability,
     .set_format = ov02c10_set_format,
     .get_format = ov02c10_get_format,
     .priv_ioctl = ov02c10_priv_ioctl,
     .del = ov02c10_delete
 };
 
 // We need manage these devices, and maybe need to add it into the private member of esp_device
 esp_cam_sensor_device_t *ov02c10_detect(esp_cam_sensor_config_t *config)
 {
     esp_cam_sensor_device_t *dev = NULL;
 
     if (config == NULL) {
         return NULL;
     }
 
     dev = calloc(1, sizeof(esp_cam_sensor_device_t));
     if (dev == NULL) {
         ESP_LOGE(TAG, "No memory for camera");
         return NULL;
     }
 
     dev->name = (char *)OV02C10_SENSOR_NAME;
     dev->sccb_handle = config->sccb_handle;
     dev->xclk_pin = config->xclk_pin;
     dev->reset_pin = config->reset_pin;
     dev->pwdn_pin = config->pwdn_pin;
     dev->sensor_port = config->sensor_port;
     dev->ops = &ov02c10_ops;
     if (config->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
         dev->cur_format = &ov02c10_format_info[CONFIG_CAMERA_OV02C10_MIPI_IF_FORMAT_INDEX_DAFAULT];
     } else {
         ESP_LOGE(TAG, "Not support DVP port");
     }
 
     // Configure sensor power, clock, and SCCB port
     if (ov02c10_power_on(dev) != ESP_OK) {
         ESP_LOGE(TAG, "Camera power on failed");
         goto err_free_handler;
     }
 
     if (ov02c10_get_sensor_id(dev, &dev->id) != ESP_OK) {
         ESP_LOGE(TAG, "Get sensor ID failed");
         goto err_free_handler;
     } else if (dev->id.pid != OV02C10_PID) {
         ESP_LOGE(TAG, "Camera sensor is not OV02C10, PID=0x%x", dev->id.pid);
         // goto err_free_handler;
     }
     ESP_LOGI(TAG, "Detected Camera sensor PID=0x%x", dev->id.pid);
 
     return dev;
 
 err_free_handler:
     ov02c10_power_off(dev);
     free(dev);
 
     return NULL;
 }
 
 #if CONFIG_CAMERA_OV02C10_AUTO_DETECT_MIPI_INTERFACE_SENSOR
 ESP_CAM_SENSOR_DETECT_FN(ov02c10_detect, ESP_CAM_SENSOR_MIPI_CSI, OV02C10_SCCB_ADDR)
 {
     ((esp_cam_sensor_config_t *)config)->sensor_port = ESP_CAM_SENSOR_MIPI_CSI;
     return ov02c10_detect(config);
 }
 #endif
 