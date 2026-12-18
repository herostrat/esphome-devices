#pragma once

#include "esphome/components/number/number.h"
#include "esphome/core/component.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

// Current limit setpoint; publishes verified readback, never optimistic.
class GaroWallboxNumber : public number::Number,
                          public Parented<GaroWallboxHub> {
 public:
  explicit GaroWallboxNumber(GaroNumberKind kind) : kind_(kind) {}
  GaroNumberKind kind() const { return kind_; }

  void control(float value) override {
    if (this->parent_ != nullptr) {
      this->parent_->request_current_limit(value);
    }
  }

 private:
  GaroNumberKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
