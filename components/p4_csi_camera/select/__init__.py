"""Select platform for P4 CSI Camera (resolution scale)."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import select
from esphome.const import ENTITY_CATEGORY_CONFIG

from .. import p4_csi_camera_ns, P4CSICamera

DEPENDENCIES = ["p4_csi_camera"]

CONF_CAMERA_ID = "camera_id"
CONF_RESOLUTION_SCALE = "resolution_scale"

P4CSICameraSelect = p4_csi_camera_ns.class_(
    "P4CSICameraSelect", select.Select, cg.Component
)

# Must match SCALE_NUMS in p4_csi_camera_select.h: the PPA hardware scaler
# quantizes to 1/16 steps, and these four are the exact safe ones
# (1920x1080 -> 1440x810 / 960x540 / 480x270).
SCALE_OPTIONS = ["100%", "75%", "50%", "25%"]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_CAMERA_ID): cv.use_id(P4CSICamera),
        cv.Optional(CONF_RESOLUTION_SCALE): select.select_schema(
            P4CSICameraSelect,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:resize",
        ),
    }
)


async def to_code(config):
    camera = await cg.get_variable(config[CONF_CAMERA_ID])

    if conf := config.get(CONF_RESOLUTION_SCALE):
        var = await select.new_select(conf, options=SCALE_OPTIONS)
        await cg.register_component(var, conf)
        cg.add(var.set_camera(camera))
