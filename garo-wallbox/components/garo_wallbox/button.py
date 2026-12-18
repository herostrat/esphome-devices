"""Button platform for the garo_wallbox hub.

``clear_inhibit`` acknowledges the latch; it sends nothing to the wallbox.
The hub clears the latch only with fresh safe telemetry and a live link.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button

from . import CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroButtonKind = garo_wallbox_ns.enum("GaroButtonKind", is_class=True)
GaroWallboxButton = garo_wallbox_ns.class_("GaroWallboxButton", button.Button)

BUTTON_KINDS = {
    "clear_inhibit": GaroButtonKind.CLEAR_INHIBIT,
}

CONF_KIND = "kind"

CONFIG_SCHEMA = button.button_schema(GaroWallboxButton).extend(
    {
        cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
        cv.Required(CONF_KIND): cv.enum(BUTTON_KINDS),
    }
)


async def to_code(config: dict[str, Any]) -> None:
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await button.new_button(config, config[CONF_KIND])
    await cg.register_parented(var, config[CONF_GARO_WALLBOX_ID])
    cg.add(hub.register_button(config[CONF_KIND], var))
