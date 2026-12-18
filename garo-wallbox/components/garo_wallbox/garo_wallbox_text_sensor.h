#pragma once

#include "esphome/components/text_sensor/text_sensor.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

class GaroWallboxTextSensor : public text_sensor::TextSensor {
 public:
  explicit GaroWallboxTextSensor(GaroTextKind kind) : kind_(kind) {}
  GaroTextKind kind() const { return kind_; }

 private:
  GaroTextKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
