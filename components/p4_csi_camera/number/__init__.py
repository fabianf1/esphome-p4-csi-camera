"""Number platform for P4 CSI Camera (JPEG quality, WB gains, AE target)."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import ENTITY_CATEGORY_CONFIG

from .. import p4_csi_camera_ns, P4CSICamera

DEPENDENCIES = ["p4_csi_camera"]

CONF_CAMERA_ID = "camera_id"
CONF_TYPE = "type"

NUM_JPEG_QUALITY = 0
NUM_WB_RED = 1
NUM_WB_GREEN = 2
NUM_WB_BLUE = 3
NUM_AE_TARGET = 4
NUM_MAX_FRAMERATE = 5

# cv.enum returns the validated key string; keep both tables keyed alike.
NUMBER_TYPES = {
    "jpeg_quality": NUM_JPEG_QUALITY,
    "white_balance_red": NUM_WB_RED,
    "white_balance_green": NUM_WB_GREEN,
    "white_balance_blue": NUM_WB_BLUE,
    "exposure_target": NUM_AE_TARGET,
    "max_framerate": NUM_MAX_FRAMERATE,
}

# type name -> (min, max, step)
NUMBER_RANGES = {
    "jpeg_quality": (10, 100, 1),
    "white_balance_red": (0.1, 4.0, 0.01),
    "white_balance_green": (0.1, 4.0, 0.01),
    "white_balance_blue": (0.1, 4.0, 0.01),
    "exposure_target": (2, 200, 1),
    "max_framerate": (0.5, 10.0, 0.5),
}

P4CSICameraNumber = p4_csi_camera_ns.class_(
    "P4CSICameraNumber", number.Number, cg.Component
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(CONF_CAMERA_ID): cv.use_id(P4CSICamera),
            cv.Optional(CONF_TYPE, default="jpeg_quality"): cv.enum(NUMBER_TYPES, lower=True),
        }
    )
    .extend(number.number_schema(P4CSICameraNumber, entity_category=ENTITY_CATEGORY_CONFIG))
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    num_type = config[CONF_TYPE]
    min_value, max_value, step = NUMBER_RANGES[num_type]

    var = await number.new_number(
        config,
        min_value=min_value,
        max_value=max_value,
        step=step,
    )
    await cg.register_component(var, config)

    camera = await cg.get_variable(config[CONF_CAMERA_ID])
    cg.add(var.set_camera(camera))
    cg.add(var.set_number_type(NUMBER_TYPES[num_type]))
