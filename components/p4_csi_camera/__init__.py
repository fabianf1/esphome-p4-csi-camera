"""ESPHome ESP32-P4 MIPI CSI Camera Component."""

import os

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_RESOLUTION
from esphome.components.esp32 import add_idf_sdkconfig_option, add_idf_component

try:
    from esphome.cpp_helpers import setup_entity
except ImportError:
    from esphome.core.entity_helpers import setup_entity

CODEOWNERS = ["@sullb"]
DEPENDENCIES = ["esp32"]
AUTO_LOAD = ["camera", "psram"]
MULTI_CONF = False

CONF_DATA_LANES = "data_lanes"
CONF_MAX_FRAMERATE = "max_framerate"
CONF_IDLE_FRAMERATE = "idle_framerate"
CONF_RESET_PIN = "reset_pin"
CONF_POWER_PIN = "power_pin"
CONF_I2C_ID = "i2c_id"
CONF_JPEG_QUALITY = "jpeg_quality"
CONF_VERTICAL_FLIP = "vertical_flip"
CONF_HORIZONTAL_FLIP = "horizontal_flip"
CONF_GAMMA = "gamma"
CONF_ISP_BRIGHTNESS = "isp_brightness"
CONF_SW_GAMMA = "sw_gamma"
CONF_SW_GAIN = "sw_gain"
CONF_SW_BLACK = "sw_black"
CONF_SW_WB_R = "sw_wb_r"
CONF_SW_WB_G = "sw_wb_g"
CONF_SW_WB_B = "sw_wb_b"
CONF_SW_AWB = "sw_awb"
CONF_AE_LOCK = "ae_lock"
CONF_LOW_LIGHT = "low_light"
CONF_LOW_LIGHT_VTS_MULT = "low_light_vts_mult"
CONF_DONT_INIT_LDO = "dont_init_ldo"
CONF_SCALE = "scale"

p4_csi_camera_ns = cg.esphome_ns.namespace("p4_csi_camera")
P4CSICamera = p4_csi_camera_ns.class_(
    "P4CSICamera", cg.PollingComponent, cg.EntityBase
)

RESOLUTIONS = {
    "1928X1092": 0,
    "1280X720": 1,
    "640X480": 2,
}

CONFIG_SCHEMA = (
    cv.ENTITY_BASE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(P4CSICamera),
            cv.Optional(CONF_RESOLUTION, default="1928X1092"): cv.one_of(
                *RESOLUTIONS, upper=True
            ),
            cv.Optional(CONF_DATA_LANES, default=2): cv.int_range(min=1, max=2),
            cv.Optional(CONF_MAX_FRAMERATE, default="2 fps"): cv.All(
                cv.framerate, cv.Range(min=0, min_included=False, max=30)
            ),
            cv.Optional(CONF_IDLE_FRAMERATE, default="0.1 fps"): cv.All(
                cv.framerate, cv.Range(min=0, max=1)
            ),
            cv.Optional(CONF_RESET_PIN): cv.int_,
            cv.Optional(CONF_POWER_PIN): cv.int_,
            cv.Optional(CONF_JPEG_QUALITY, default=40): cv.int_range(min=10, max=100),
            cv.Optional(CONF_VERTICAL_FLIP, default=False): cv.boolean,
            cv.Optional(CONF_HORIZONTAL_FLIP, default=False): cv.boolean,
            cv.Optional(CONF_GAMMA, default=0.7): cv.All(
                cv.float_range(min=0.1, max=2.5)
            ),
            cv.Optional(CONF_ISP_BRIGHTNESS, default=0): cv.int_range(min=-16, max=16),
            # Software tone mapping. The esp_ipa pipeline drives the ISP
            # gamma/contrast, so these stay neutral (1.0/1.0/0) unless you
            # deliberately want a software curve on top of the ISP tuning.
            cv.Optional(CONF_SW_GAMMA, default=0.55): cv.All(
                cv.float_range(min=0.1, max=2.5)
            ),
            cv.Optional(CONF_SW_GAIN, default=1.0): cv.All(
                cv.float_range(min=0.1, max=8.0)
            ),
            cv.Optional(CONF_SW_BLACK, default=0): cv.int_range(min=0, max=128),
            # Software white-balance gains, neutral at 1.0. The esp_ipa
            # AWB/CCM pipeline owns colour; use these only to compensate an
            # untuned or misbehaving ISP by hand.
            cv.Optional(CONF_SW_WB_R, default=1.0): cv.All(
                cv.float_range(min=0.1, max=4.0)
            ),
            cv.Optional(CONF_SW_WB_G, default=1.0): cv.All(
                cv.float_range(min=0.1, max=4.0)
            ),
            cv.Optional(CONF_SW_WB_B, default=1.0): cv.All(
                cv.float_range(min=0.1, max=4.0)
            ),
            # Gray-world software auto white balance. Drives the sw_wb_* gains
            # per frame so the channel means converge on neutral; the sw_wb_*
            # values above are only the boot/warm-start point. The ISP's
            # hardware WB module needs an ECO5 chip, so on rev1.3 boards this
            # is the only automatic colour correction available.
            cv.Optional(CONF_SW_AWB, default=False): cv.boolean,
            # Lock auto exposure at boot. While unlocked, the "AE Target"
            # number is enforced in software (mean-luma feedback on the
            # software gain); locked, exposure is frozen (software gain hold
            # + the sensor-side esp_ipa AGC disabled). The sensor-side
            # AE-target register write is best-effort only - it has no
            # visible effect on rev1.3 boards.
            cv.Optional(CONF_AE_LOCK, default=False): cv.boolean,
            # Boot state of the low-light mode (runtime-switchable via the
            # "Low Light" switch entity). When enabled, the sensor's frame
            # length is multiplied by low_light_vts_mult so the AE can use a
            # proportionally longer exposure in the dark - far less grain
            # than analog+digital gain, at the cost of sensor fps (~30/N).
            # The processing pipeline needs ~300 ms per full frame anyway,
            # so the slower sensor rate is normally invisible. Motion blur
            # grows with the exposure; mains flicker can band.
            cv.Optional(CONF_LOW_LIGHT, default=False): cv.boolean,
            cv.Optional(CONF_LOW_LIGHT_VTS_MULT, default=4): cv.int_range(min=2, max=16),
            # Boot default for the resolution scale (runtime-switchable via
            # the "Resolution Scale" select entity). The PPA hardware
            # scaler does the resize by DMA; 0.75/0.5/0.25 are the exact
            # 12/16, 8/16 and 4/16 steps (1440x810 / 960x540 / 480x270).
            cv.Optional(CONF_SCALE, default=1.0): cv.one_of(1.0, 0.75, 0.5, 0.25),
            # Set true when the YAML declares an esp_ldo channel for the MIPI
            # PHY (mandatory with a mipi_dsi display): both the DSI and CSI
            # PHYs run from LDO channel 3, and the esp_ldo component must be
            # its single owner - esp_video's own LDO init would otherwise
            # fail to acquire the already-owned channel. Leave false (the
            # default) when no display is configured; then esp_video powers
            # the PHY itself and no esp_ldo entry is needed.
            cv.Optional(CONF_DONT_INIT_LDO, default=False): cv.boolean,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    cg.add_define("USE_CAMERA")
    var = cg.new_Pvariable(config[CONF_ID])
    await setup_entity(var, config, "camera")
    await cg.register_component(var, config)

    cg.add(var.set_data_lanes(config[CONF_DATA_LANES]))
    cg.add(var.set_max_update_interval(int(1000 / config[CONF_MAX_FRAMERATE])))

    if config[CONF_IDLE_FRAMERATE] == 0:
        cg.add(var.set_idle_update_interval(0))
    else:
        cg.add(var.set_idle_update_interval(int(1000 / config[CONF_IDLE_FRAMERATE])))

    if CONF_RESET_PIN in config:
        cg.add(var.set_reset_pin(config[CONF_RESET_PIN]))
    if CONF_POWER_PIN in config:
        cg.add(var.set_power_pin(config[CONF_POWER_PIN]))

    cg.add(var.set_jpeg_quality(config[CONF_JPEG_QUALITY]))
    cg.add(var.set_vertical_flip(config[CONF_VERTICAL_FLIP]))
    cg.add(var.set_horizontal_flip(config[CONF_HORIZONTAL_FLIP]))
    cg.add(var.set_gamma(config[CONF_GAMMA]))
    cg.add(var.set_isp_brightness(config[CONF_ISP_BRIGHTNESS]))
    cg.add(var.set_sw_gamma(config[CONF_SW_GAMMA]))
    cg.add(var.set_sw_gain(config[CONF_SW_GAIN]))
    cg.add(var.set_sw_black(config[CONF_SW_BLACK]))
    cg.add(var.set_sw_wb_r(config[CONF_SW_WB_R]))
    cg.add(var.set_sw_wb_g(config[CONF_SW_WB_G]))
    cg.add(var.set_sw_wb_b(config[CONF_SW_WB_B]))
    cg.add(var.set_sw_awb(config[CONF_SW_AWB]))
    cg.add(var.set_ae_lock(config[CONF_AE_LOCK]))
    cg.add(var.set_low_light(config[CONF_LOW_LIGHT]))
    cg.add(var.set_low_light_vts_mult(config[CONF_LOW_LIGHT_VTS_MULT]))
    cg.add(var.set_dont_init_ldo(config[CONF_DONT_INIT_LDO]))
    cg.add(var.set_scale(config[CONF_SCALE]))

    cg.add_define("USE_P4_CSI_CAMERA")

    # ESP-IDF SDK config options needed for CSI camera
    for opt, val in {
        "CONFIG_CAMERA_OV02C10": True,
        "CONFIG_CAMERA_OV02C10_AUTO_DETECT_MIPI_INTERFACE_SENSOR": True,
        "CONFIG_MIPI_CSI_ISR_IRAM_SAFE": False,
        "CONFIG_JPEG_ENABLE_ENCODE_ENGINE": True,
        "CONFIG_VFS_SUPPORT_IO": True,
        "CONFIG_VFS_SUPPORT_DIR": True,
        "CONFIG_VFS_SUPPORT_SELECT": True,
        "CONFIG_VFS_SUPPORT_TERMIOS": True,
        "CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE": True,
        "CONFIG_ESP_VIDEO_ENABLE_ISP_VIDEO_DEVICE": True,
        "CONFIG_ESP_VIDEO_ENABLE_ISP": True,
        "CONFIG_ESP_VIDEO_ENABLE_ISP_PIPELINE_CONTROLLER": True,
        "CONFIG_ESP_VIDEO_DISABLE_MIPI_CSI_DRIVER_BACKUP_BUFFER": True,
        # IPA algorithm modules. esp_ipa is a build-time code generator: it
        # compiles the per-sensor JSON tuning file into esp_video_ipa_config.c.
        # Without these switches the pipeline is created but every algorithm
        # is a no-op, so the ISP stays untuned. (There is no CONFIG_ESP_IPA_ENABLED
        # symbol — the pipeline itself is enabled by CONFIG_ESP_VIDEO_ENABLE_ISP
        # plus a non-NULL esp_ipa_pipeline_get_config() result.)
        "CONFIG_ESP_IPA_IAN_ALGORITHM": True,
        "CONFIG_ESP_IPA_ADN_ALGORITHM": True,
        "CONFIG_ESP_IPA_AWB_ALGORITHM": True,
        "CONFIG_ESP_IPA_ACC_ALGORITHM": True,
        "CONFIG_ESP_IPA_AGC_ALGORITHM": True,
        "CONFIG_ESP_IPA_AEN_ALGORITHM": True,
        "CONFIG_ESP_IPA_ATC_ALGORITHM": True,
        "CONFIG_ESP_IPA_DETECT_METHOD_DYNAMIC_LINK": True,
        "CONFIG_ESP_TASK_WDT_TIMEOUT_S": 120,
        "CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0": False,
        "CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1": False,
    }.items():
        add_idf_sdkconfig_option(opt, val)

    # Vendored IDF components (see idf_components/ at the repo root):
    # a minimal, pruned copy of Espressif's esp-video-components carrying the
    # one local addition this project needs - the OV02C10 sensor driver plus
    # its IPA JSON tuning file (sensors/ov02c10/cfg/ov02c10_default.json) and
    # the project_include.cmake branch that registers it with esp_ipa.
    # Without a JSON the codegen emits a stub whose esp_ipa_pipeline_get_config()
    # returns NULL, esp_video_init() skips the ISP pipeline and the camera
    # runs untuned.
    #
    # Upstream of the vendored tree: github.com/espressif/esp-video-components
    # (fork commit 3b96a69). Pruned to: esp_video (no examples/test_apps, no
    # esp_h264/usb_host_uvc registry deps), esp_cam_sensor (ov02c10 as the
    # only sensor), esp_ipa (only the IDF-5.5 prebuilt lib), esp_sccb_intf.
    # The four must stay siblings: the manifests reference each other via
    # override_path (esp_video -> ../esp_cam_sensor, ../esp_ipa;
    # esp_cam_sensor -> ../esp_sccb_intf).
    #
    # This file is <repo>/components/p4_csi_camera/__init__.py, so three
    # dirnames get to the repo root.
    IDF_COMPONENTS_DIR = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "idf_components",
    )

    add_idf_component(
        name="esp_video",
        path=os.path.join(IDF_COMPONENTS_DIR, "esp_video"),
    )
    add_idf_component(
        name="esp_cam_sensor",
        path=os.path.join(IDF_COMPONENTS_DIR, "esp_cam_sensor"),
    )
    add_idf_component(
        name="esp_ipa",
        path=os.path.join(IDF_COMPONENTS_DIR, "esp_ipa"),
    )
