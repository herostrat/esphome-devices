"""Switch platform for the garo_wallbox hub.

``control_enabled``: runtime safety arm, always restored OFF.
``charge_enable``: desired sl state (requires allow_power_toggle).
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import final_validate as fv
from esphome.components import switch
from esphome.const import CONF_INITIAL_STATE, CONF_RESTORE_MODE, CONF_RESTORE_STATE

from . import CONF_ALLOW_POWER_TOGGLE, CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroSwitchKind = garo_wallbox_ns.enum("GaroSwitchKind", is_class=True)
GaroWallboxSwitch = garo_wallbox_ns.class_("GaroWallboxSwitch", switch.Switch)

SWITCH_KINDS = {
    "control_enabled": GaroSwitchKind.CONTROL_ENABLED,
    "charge_enable": GaroSwitchKind.CHARGE_ENABLE,
}

CONF_KIND = "kind"


def _kind_is(config: dict[str, Any], suffix: str) -> bool:
    """True iff the validated kind enum is the named enumerator.

    Never equality-compare MockObj enums: equality builds a truthy C++
    expression object, firing for every kind. Compare the string form.
    """
    value = config.get(CONF_KIND)
    if value is None:
        return False
    text = str(value)
    # Accept both raw YAML key and 'ns::EnumClass::ENUMERATOR' string.
    return text == suffix.lower() or text.endswith("::" + suffix)


def _validate_arm_restore(config: dict[str, Any]) -> dict[str, Any]:
    """The control_enabled safety arm may never restore ON.

    Rejects restore_mode other than ALWAYS_OFF, initial_state: true, and
    any restore_state block.
    """
    if _kind_is(config, "CONTROL_ENABLED"):
        if CONF_RESTORE_STATE in config:
            raise cv.Invalid(
                "garo_wallbox: the control_enabled arm switch must not "
                "use restore_state (it can restore armed); use "
                "restore_mode: ALWAYS_OFF only"
            )
        if config.get(CONF_INITIAL_STATE) is True:
            raise cv.Invalid(
                "garo_wallbox: the control_enabled arm switch must not "
                "use initial_state (it can restore armed); use "
                "restore_mode: ALWAYS_OFF only"
            )
        mode = config.get(CONF_RESTORE_MODE)
        if mode is not None and not str(mode).endswith("ALWAYS_OFF"):
            raise cv.Invalid(
                "garo_wallbox: the control_enabled arm switch must use "
                "restore_mode: ALWAYS_OFF (it may never restore armed)"
            )
    return config


CONFIG_SCHEMA = cv.All(
    switch.switch_schema(GaroWallboxSwitch).extend(
        {
            cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
            cv.Required(CONF_KIND): cv.enum(SWITCH_KINDS),
        }
    ),
    _validate_arm_restore,
)


def _validate_charge_enable_toggle(config: dict[str, Any]) -> dict[str, Any]:
    """charge_enable requires allow_power_toggle on the hub."""
    if _kind_is(config, "CHARGE_ENABLE"):
        hub = fv.get_declaring_config(config[CONF_GARO_WALLBOX_ID])
        if not hub.get(CONF_ALLOW_POWER_TOGGLE, False):
            raise cv.Invalid(
                "garo_wallbox: charge_enable requires allow_power_toggle: true on the hub (C2 only)"
            )
    return config


FINAL_VALIDATE_SCHEMA = _validate_charge_enable_toggle


async def to_code(config: dict[str, Any]) -> None:
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await switch.new_switch(config, config[CONF_KIND])
    await cg.register_parented(var, config[CONF_GARO_WALLBOX_ID])
    cg.add(hub.register_switch(config[CONF_KIND], var))
