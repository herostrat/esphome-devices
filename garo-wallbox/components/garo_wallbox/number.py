"""Number platform for the garo_wallbox hub.

Publishes the verified ``ra.soft`` readback, never an optimistic value.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import final_validate as fv
from esphome.components import number
from esphome.const import CONF_MAX_VALUE, CONF_MIN_VALUE, CONF_STEP

from . import CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroNumberKind = garo_wallbox_ns.enum("GaroNumberKind", is_class=True)
GaroWallboxNumber = garo_wallbox_ns.class_("GaroWallboxNumber", number.Number)

NUMBER_KINDS = {
    "current_limit": GaroNumberKind.CURRENT_LIMIT,
}

CONF_KIND = "kind"


def _min_value_is_six(value: Any) -> float:
    """Entity floor is fixed at the 6 A product minimum."""
    result = float(value)
    if result != 6.0:
        raise cv.Invalid("garo_wallbox: number min_value must be 6 (the 6 A floor)")
    return result


CONFIG_SCHEMA = number.number_schema(GaroWallboxNumber).extend(
    {
        cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
        cv.Required(CONF_KIND): cv.enum(NUMBER_KINDS),
        cv.Optional(CONF_MIN_VALUE, default=6.0): _min_value_is_six,
        cv.Required(CONF_MAX_VALUE): cv.float_,
        cv.Optional(CONF_STEP, default=1.0): cv.float_,
    }
)


def _validate_cap_mirror(config: dict[str, Any]) -> dict[str, Any]:
    """max_value must mirror the hub max_current_limit."""
    hub = fv.get_declaring_config(config[CONF_GARO_WALLBOX_ID])
    cap = hub.get("max_current_limit")
    if cap is not None and float(config[CONF_MAX_VALUE]) != float(cap):
        raise cv.Invalid(
            "garo_wallbox: number max_value must mirror the hub "
            f"max_current_limit ({cap}); got {config[CONF_MAX_VALUE]}"
        )
    return config


FINAL_VALIDATE_SCHEMA = _validate_cap_mirror


async def to_code(config: dict[str, Any]) -> None:
    # The hub's to_code records the validated cap module-side.
    from . import _validated_max_current_limit

    cap = _validated_max_current_limit()
    if cap is not None and float(config[CONF_MAX_VALUE]) != float(cap):
        raise cv.Invalid(
            "garo_wallbox: number max_value must mirror the hub "
            f"max_current_limit ({cap}); got {config[CONF_MAX_VALUE]}"
        )
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await number.new_number(
        config,
        config[CONF_KIND],
        min_value=config[CONF_MIN_VALUE],
        max_value=config[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )
    await cg.register_parented(var, config[CONF_GARO_WALLBOX_ID])
    cg.add(hub.register_number(config[CONF_KIND], var))
