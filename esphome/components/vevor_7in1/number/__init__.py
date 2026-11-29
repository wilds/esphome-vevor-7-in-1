# SPDX-License-Identifier: GPL-3.0-or-later
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number

from .. import CONF_VEVOR_7IN1_ID, Vevor7in1, vevor_7in1_ns

DEPENDENCIES = ["vevor_7in1"]

CONF_TYPE = "type"

VevorParameter = vevor_7in1_ns.class_(
    "VevorParameter", number.Number, cg.Parented.template(Vevor7in1)
)

PARAMETERS = {
    "station_id": (2, 0.0, 65535.0, 1.0),
}

CONFIG_SCHEMA = number.number_schema(VevorParameter).extend(
    {
        cv.GenerateID(CONF_VEVOR_7IN1_ID): cv.use_id(Vevor7in1),
        cv.Required(CONF_TYPE): cv.one_of(*PARAMETERS, lower=True),
    }
)


async def to_code(config):
    slug, low, high, step = PARAMETERS[config[CONF_TYPE]]
    var = await number.new_number(config, min_value=low, max_value=high, step=step)
    parent = await cg.get_variable(config[CONF_VEVOR_7IN1_ID])
    cg.add(var.set_parent(parent))
    cg.add(var.set_parameter(slug))
