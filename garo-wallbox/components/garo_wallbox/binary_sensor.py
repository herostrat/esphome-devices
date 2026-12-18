"""Binary sensor platform for the garo_wallbox hub.

Kind names must match GaroBinaryKind in garo_wallbox.h.
Stale values publish ``false``; ``link_state`` marks the data invalid.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor

from . import CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroBinaryKind = garo_wallbox_ns.enum("GaroBinaryKind", is_class=True)
GaroWallboxBinarySensor = garo_wallbox_ns.class_(
    "GaroWallboxBinarySensor", binary_sensor.BinarySensor
)

BINARY_SENSOR_KINDS = {
    "power_activated": GaroBinaryKind.POWER_ACTIVATED,
    "is_charging": GaroBinaryKind.IS_CHARGING,
    "is_fault": GaroBinaryKind.IS_FAULT,
    "overheat_alarm": GaroBinaryKind.OVERHEAT_ALARM,
    "rfid_reader_present": GaroBinaryKind.RFID_READER_PRESENT,
    "pending_reset": GaroBinaryKind.PENDING_RESET,
    "rfid_request": GaroBinaryKind.RFID_REQUEST,
    "meter_read_ok": GaroBinaryKind.METER_READ_OK,
    "ec_active_lb": GaroBinaryKind.EC_ACTIVE_LB,
    "rl_active_lb": GaroBinaryKind.RL_ACTIVE_LB,
    "link_ok": GaroBinaryKind.LINK_OK,
    "control_inhibited": GaroBinaryKind.CONTROL_INHIBITED,
    "control_armed": GaroBinaryKind.CONTROL_ARMED,
    "thermal_alarm_latched": GaroBinaryKind.THERMAL_ALARM_LATCHED,
}

CONF_KIND = "kind"

CONFIG_SCHEMA = binary_sensor.binary_sensor_schema(GaroWallboxBinarySensor).extend(
    {
        cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
        cv.Required(CONF_KIND): cv.enum(BINARY_SENSOR_KINDS),
    }
)


async def to_code(config: dict[str, Any]) -> None:
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await binary_sensor.new_binary_sensor(config, config[CONF_KIND])
    cg.add(hub.register_binary_sensor(config[CONF_KIND], var))
