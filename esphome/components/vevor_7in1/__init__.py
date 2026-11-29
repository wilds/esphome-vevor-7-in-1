# SPDX-License-Identifier: GPL-3.0-or-later
import esphome.automation as automation
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import cc1101
from esphome.const import CONF_ID

CODEOWNERS = ["@projet-vevor-7in1"]
DEPENDENCIES = ["cc1101"]

CONF_RADIO_ID = "radio_id"
CONF_ON_FRAME = "on_frame"
CONF_STATION_ID = "station_id"
CONF_VEVOR_7IN1_ID = "vevor_7in1_id"

vevor_7in1_ns = cg.esphome_ns.namespace("vevor_7in1")
Vevor7in1 = vevor_7in1_ns.class_(
    "Vevor7in1",
    cg.Component,
    cc1101.CC1101Listener,
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Vevor7in1),
            cv.Required(CONF_RADIO_ID): cv.use_id(cc1101.CC1101Component),
            cv.Optional(CONF_STATION_ID, default=0): cv.int_range(min=0, max=0xFFFF),
            cv.Optional(CONF_ON_FRAME): automation.validate_automation(single=True),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    radio = await cg.get_variable(config[CONF_RADIO_ID])
    cg.add(var.set_radio(radio))

    cg.add(var.set_station_id(config[CONF_STATION_ID]))

    if CONF_ON_FRAME in config:
        await automation.build_automation(
            var.get_frame_trigger(),
            [(cg.std_vector.template(cg.uint8), "x")],
            config[CONF_ON_FRAME],
        )
