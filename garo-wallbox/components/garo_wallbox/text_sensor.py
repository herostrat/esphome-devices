"""Text sensor platform for the garo_wallbox hub.

Kind names must match GaroTextKind in garo_wallbox.h.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor

from . import CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroTextKind = garo_wallbox_ns.enum("GaroTextKind", is_class=True)
GaroWallboxTextSensor = garo_wallbox_ns.class_("GaroWallboxTextSensor", text_sensor.TextSensor)

TEXT_SENSOR_KINDS = {
    "charging_state": GaroTextKind.CHARGING_STATE,
    "fault_state": GaroTextKind.FAULT_STATE,
    "firmware_version": GaroTextKind.FIRMWARE_VERSION,
    "product_id": GaroTextKind.PRODUCT_ID,
    "serial_number": GaroTextKind.SERIAL_NUMBER,
    "cpu_type": GaroTextKind.CPU_TYPE,
    "meter_type": GaroTextKind.METER_TYPE,
    "meter_serial": GaroTextKind.METER_SERIAL,
    "grid_net_type": GaroTextKind.GRID_NET_TYPE,
    "rfid_reader_status": GaroTextKind.RFID_READER_STATUS,
    "link_state": GaroTextKind.LINK_STATE,
    "bootloader_text": GaroTextKind.BOOTLOADER_TEXT,
    "last_event": GaroTextKind.LAST_EVENT,
    "rfid_tag": GaroTextKind.RFID_TAG,
    "event_serial": GaroTextKind.EVENT_SERIAL,
    "rtc_time": GaroTextKind.RTC_TIME,
    "master_role": GaroTextKind.MASTER_ROLE,
    "twin_topology": GaroTextKind.TWIN_TOPOLOGY,
    "twin_serial": GaroTextKind.TWIN_SERIAL,
    "dip_summary": GaroTextKind.DIP_SUMMARY,
    "control_state": GaroTextKind.CONTROL_STATE,
    "last_control_result": GaroTextKind.LAST_CONTROL_RESULT,
}

CONF_KIND = "kind"

CONFIG_SCHEMA = text_sensor.text_sensor_schema(GaroWallboxTextSensor).extend(
    {
        cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
        cv.Required(CONF_KIND): cv.enum(TEXT_SENSOR_KINDS),
    }
)


async def to_code(config: dict[str, Any]) -> None:
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await text_sensor.new_text_sensor(config, config[CONF_KIND])
    cg.add(hub.register_text_sensor(config[CONF_KIND], var))
