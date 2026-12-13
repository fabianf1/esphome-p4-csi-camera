"""Switch platform for P4 CSI Camera (flips, AE lock, auto white balance)."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from esphome.const import ENTITY_CATEGORY_CONFIG

from .. import p4_csi_camera_ns, P4CSICamera

DEPENDENCIES = ["p4_csi_camera"]

CONF_CAMERA_ID = "camera_id"
CONF_VERTICAL_FLIP = "vertical_flip"
CONF_HORIZONTAL_FLIP = "horizontal_flip"
CONF_AE_LOCK = "ae_lock"
CONF_AWB = "awb"
CONF_LOW_LIGHT = "low_light"

P4CSICameraSwitch = p4_csi_camera_ns.class_(
    "P4CSICameraSwitch", switch.Switch, cg.Component
)

SWITCH_MODE_VERTICAL = 0
SWITCH_MODE_HORIZONTAL = 1
SWITCH_MODE_AE_LOCK = 2
SWITCH_MODE_AWB = 3
SWITCH_MODE_LOW_LIGHT = 4

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_CAMERA_ID): cv.use_id(P4CSICamera),
        cv.Optional(CONF_VERTICAL_FLIP): switch.switch_schema(
            P4CSICameraSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:flip-vertical",
        ),
        cv.Optional(CONF_HORIZONTAL_FLIP): switch.switch_schema(
            P4CSICameraSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:flip-horizontal",
        ),
        cv.Optional(CONF_AE_LOCK): switch.switch_schema(
            P4CSICameraSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:lock",
        ),
        cv.Optional(CONF_AWB): switch.switch_schema(
            P4CSICameraSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:white-balance-auto",
        ),
        cv.Optional(CONF_LOW_LIGHT): switch.switch_schema(
            P4CSICameraSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:weather-night",
        ),
    }
)


async def to_code(config):
    camera = await cg.get_variable(config[CONF_CAMERA_ID])

    for key, mode in (
        (CONF_VERTICAL_FLIP, SWITCH_MODE_VERTICAL),
        (CONF_HORIZONTAL_FLIP, SWITCH_MODE_HORIZONTAL),
        (CONF_AE_LOCK, SWITCH_MODE_AE_LOCK),
        (CONF_AWB, SWITCH_MODE_AWB),
        (CONF_LOW_LIGHT, SWITCH_MODE_LOW_LIGHT),
    ):
        if key in config:
            conf = config[key]
            var = await switch.new_switch(conf)
            await cg.register_component(var, conf)
            cg.add(var.set_camera(camera))
            cg.add(var.set_switch_mode(mode))
