"""Sensor platform for the garo_wallbox hub.

Kind names must match GaroSensorKind in garo_wallbox.h.
``charging_power`` and ``current_l*`` are scaled (W / mA inferred);
``*_raw`` sensors carry unscaled wire values. Energy counters have no
known unit.
"""

from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor

from . import CONF_GARO_WALLBOX_ID, GaroWallboxHub, garo_wallbox_ns

GaroSensorKind = garo_wallbox_ns.enum("GaroSensorKind", is_class=True)
GaroWallboxSensor = garo_wallbox_ns.class_("GaroWallboxSensor", sensor.Sensor)

SENSOR_KINDS = {
    "charging_power": GaroSensorKind.CHARGING_POWER,
    "inst_power_raw": GaroSensorKind.INST_POWER_RAW,
    "current_l1": GaroSensorKind.CURRENT_L1,
    "current_l2": GaroSensorKind.CURRENT_L2,
    "current_l3": GaroSensorKind.CURRENT_L3,
    "current_l1_raw": GaroSensorKind.CURRENT_L1_RAW,
    "current_l2_raw": GaroSensorKind.CURRENT_L2_RAW,
    "current_l3_raw": GaroSensorKind.CURRENT_L3_RAW,
    "phase_power_l1_raw": GaroSensorKind.PHASE_POWER_L1_RAW,
    "phase_power_l2_raw": GaroSensorKind.PHASE_POWER_L2_RAW,
    "phase_power_l3_raw": GaroSensorKind.PHASE_POWER_L3_RAW,
    "energy_counter_raw": GaroSensorKind.ENERGY_COUNTER_RAW,
    "event_energy_raw": GaroSensorKind.EVENT_ENERGY_RAW,
    "pp_level": GaroSensorKind.PP_LEVEL,
    "charging_status_code": GaroSensorKind.CHARGING_STATUS_CODE,
    "temperature": GaroSensorKind.TEMPERATURE,
    "warning_temperature": GaroSensorKind.WARNING_TEMPERATURE,
    "cutoff_temperature": GaroSensorKind.CUTOFF_TEMPERATURE,
    "factory_limit": GaroSensorKind.FACTORY_LIMIT,
    "switch_limit": GaroSensorKind.SWITCH_LIMIT,
    "soft_limit": GaroSensorKind.SOFT_LIMIT,
    "hard_limit": GaroSensorKind.HARD_LIMIT,
    "eventcode": GaroSensorKind.EVENTCODE,
    "event_meter_status": GaroSensorKind.EVENT_METER_STATUS,
    "event_count": GaroSensorKind.EVENT_COUNT,
    "meter_type_code": GaroSensorKind.METER_TYPE_CODE,
    "product_id_code": GaroSensorKind.PRODUCT_ID_CODE,
    "rfid_status_code": GaroSensorKind.RFID_STATUS_CODE,
    "firmware_charge_limit": GaroSensorKind.FIRMWARE_CHARGE_LIMIT,
    "pp_level_config": GaroSensorKind.PP_LEVEL_CONFIG,
    "cp_level_high": GaroSensorKind.CP_LEVEL_HIGH,
    "cp_level_low": GaroSensorKind.CP_LEVEL_LOW,
    "sw1_value": GaroSensorKind.SW1_VALUE,
    "sw2_value": GaroSensorKind.SW2_VALUE,
    "master_mode_code": GaroSensorKind.MASTER_MODE_CODE,
    "lb_phase_config": GaroSensorKind.LB_PHASE_CONFIG,
    "ec_max_phase_current": GaroSensorKind.EC_MAX_PHASE_CURRENT,
    "ec_max_phase_power_kw": GaroSensorKind.EC_MAX_PHASE_POWER_KW,
    "ec_phase": GaroSensorKind.EC_PHASE,
    "rl_max_phase_current": GaroSensorKind.RL_MAX_PHASE_CURRENT,
    "rl_max_phase_power_kw": GaroSensorKind.RL_MAX_PHASE_POWER_KW,
    "rl_phase": GaroSensorKind.RL_PHASE,
    "wq_left_min": GaroSensorKind.WQ_LEFT_MIN,
    "wq_right_min": GaroSensorKind.WQ_RIGHT_MIN,
    "twin_switch_limit": GaroSensorKind.TWIN_SWITCH_LIMIT,
    "last_frame_age_s": GaroSensorKind.LAST_FRAME_AGE_S,
    "frame_count": GaroSensorKind.FRAME_COUNT,
    "xor_error_count": GaroSensorKind.XOR_ERROR_COUNT,
    "length_error_count": GaroSensorKind.LENGTH_ERROR_COUNT,
    "timeout_count": GaroSensorKind.TIMEOUT_COUNT,
    "retry_count": GaroSensorKind.RETRY_COUNT,
    "tx_count": GaroSensorKind.TX_COUNT,
    "command_latency_ms": GaroSensorKind.COMMAND_LATENCY_MS,
    "current_limit_max_allowed": GaroSensorKind.CURRENT_LIMIT_MAX_ALLOWED,
    "control_writes": GaroSensorKind.CONTROL_WRITES,
    "control_rejects": GaroSensorKind.CONTROL_REJECTS,
    "control_failures": GaroSensorKind.CONTROL_FAILURES,
    "effective_warning_temperature": GaroSensorKind.EFFECTIVE_WARNING_TEMPERATURE,
}

CONF_KIND = "kind"

CONFIG_SCHEMA = sensor.sensor_schema(GaroWallboxSensor).extend(
    {
        cv.Required(CONF_GARO_WALLBOX_ID): cv.use_id(GaroWallboxHub),
        cv.Required(CONF_KIND): cv.enum(SENSOR_KINDS),
    }
)


async def to_code(config: dict[str, Any]) -> None:
    hub = await cg.get_variable(config[CONF_GARO_WALLBOX_ID])
    var = await sensor.new_sensor(config, config[CONF_KIND])
    cg.add(hub.register_sensor(config[CONF_KIND], var))
