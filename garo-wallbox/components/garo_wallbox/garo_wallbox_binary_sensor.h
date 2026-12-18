#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

class GaroWallboxBinarySensor : public binary_sensor::BinarySensor {
 public:
  explicit GaroWallboxBinarySensor(GaroBinaryKind kind) : kind_(kind) {}
  GaroBinaryKind kind() const { return kind_; }

 private:
  GaroBinaryKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
