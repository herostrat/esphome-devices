#pragma once

#include "esphome/components/sensor/sensor.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

class GaroWallboxSensor : public sensor::Sensor {
 public:
  explicit GaroWallboxSensor(GaroSensorKind kind) : kind_(kind) {}
  GaroSensorKind kind() const { return kind_; }

 private:
  GaroSensorKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
