"""ESPHome external component for the GARO GLB wallbox AVR link.

Telemetry and bounded control (st/sl); writes require the runtime arm switch.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart
from esphome.const import CONF_ID, CONF_UART_ID

CONF_GARO_WALLBOX_ID = "garo_wallbox_id"
CONF_RFID_POLICY = "rfid_policy"
CONF_STRICT_VALIDATION = "strict_validation"
CONF_POLL_INTERVALS = "poll_intervals"
CONF_DIAGNOSTIC_INTERVAL = "diagnostic_interval"
CONF_MAX_CURRENT_LIMIT = "max_current_limit"
CONF_ALLOW_POWER_TOGGLE = "allow_power_toggle"
CONF_ALLOW_ST_WHILE_CHARGING = "allow_st_while_charging"
CONF_ARM_TIMEOUT = "arm_timeout"

# Validated deployment cap shared with the number platform.
_validated_cap: int | None = None


def _validated_max_current_limit() -> int | None:
    return _validated_cap


garo_wallbox_ns = cg.esphome_ns.namespace("garo_wallbox")
GaroWallboxHub = garo_wallbox_ns.class_("GaroWallboxHub", cg.Component, uart.UARTDevice)

# Poll interval keys (YAML) -> C++ setter method names on the hub.
POLL_INTERVAL_METHODS = {
    "rc": "set_poll_interval_rc",
    "rs": "set_poll_interval_rs",
    "re_charging": "set_poll_interval_re_charging",
    "re_idle": "set_poll_interval_re_idle",
    "ra": "set_poll_interval_ra",
    "id": "set_poll_interval_id",
    "hy": "set_poll_interval_hy",
    "config": "set_poll_interval_config",
    "ec": "set_poll_interval_ec",
    "rl": "set_poll_interval_rl",
}

_HUB_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_ID): cv.declare_id(GaroWallboxHub),
        cv.Required(CONF_UART_ID): cv.use_id(uart.UARTComponent),
        # No update_interval: the hub is a plain Component (not
        # PollingComponent), so ESPHome must not generate a setter for it.
        cv.Optional(CONF_DIAGNOSTIC_INTERVAL, default="5s"): cv.positive_time_period_milliseconds,
        cv.Required(CONF_MAX_CURRENT_LIMIT): cv.All(cv.int_, cv.Range(min=6, max=32)),
        cv.Optional(CONF_ALLOW_POWER_TOGGLE, default=False): cv.boolean,
        cv.Optional(CONF_ALLOW_ST_WHILE_CHARGING, default=False): cv.boolean,
        # Arm lifetime; 0s disables auto-disarm.
        cv.Optional(CONF_ARM_TIMEOUT, default="5min"): cv.positive_time_period_milliseconds,
        # Only "passive" is supported: events are published, never answered.
        cv.Optional(CONF_RFID_POLICY, default="passive"): cv.enum({"passive": "passive"}),
        # Strict validation is mandatory; false is rejected at config time.
        cv.Optional(CONF_STRICT_VALIDATION, default=True): cv.boolean,
        cv.Optional(CONF_POLL_INTERVALS): cv.Schema(
            {
                cv.Optional(key): cv.positive_time_period_milliseconds
                for key in POLL_INTERVAL_METHODS
            }
        ),
    }
)


def _validate_hub_keys(config: dict[str, Any]) -> dict[str, Any]:
    """Cross-field validation; fails at `esphome config` time."""
    if not config.get(CONF_STRICT_VALIDATION, True):
        raise cv.Invalid(
            "garo_wallbox: strict_validation=false is not supported; "
            "strict length/XOR/minimum-length validation is mandatory"
        )
    return config


CONFIG_SCHEMA = cv.All(_HUB_SCHEMA, _validate_hub_keys)


async def to_code(config: dict[str, Any]) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_max_current_limit(config[CONF_MAX_CURRENT_LIMIT]))
    cg.add(var.set_allow_power_toggle(config[CONF_ALLOW_POWER_TOGGLE]))
    cg.add(var.set_allow_st_while_charging(config[CONF_ALLOW_ST_WHILE_CHARGING]))
    cg.add(var.set_arm_timeout_ms(config[CONF_ARM_TIMEOUT]))
    global _validated_cap
    _validated_cap = config[CONF_MAX_CURRENT_LIMIT]
    if CONF_DIAGNOSTIC_INTERVAL in config:
        cg.add(var.set_diagnostic_interval_ms(config[CONF_DIAGNOSTIC_INTERVAL]))
    poll_intervals = config.get(CONF_POLL_INTERVALS) or {}
    for key, method_name in POLL_INTERVAL_METHODS.items():
        if key in poll_intervals:
            cg.add(getattr(var, method_name)(poll_intervals[key]))
