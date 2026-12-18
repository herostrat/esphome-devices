#pragma once

#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

// CONTROL_ENABLED: runtime safety arm (never restores armed).
// CHARGE_ENABLE: desired sl state; publishes rc.powerActivated readback.
class GaroWallboxSwitch : public switch_::Switch,
                          public Parented<GaroWallboxHub> {
 public:
  explicit GaroWallboxSwitch(GaroSwitchKind kind) : kind_(kind) {}
  GaroSwitchKind kind() const { return kind_; }

  void write_state(bool value) override {
    if (this->parent_ == nullptr) return;
    switch (this->kind_) {
      case GaroSwitchKind::CONTROL_ENABLED:
        this->parent_->set_control_armed(value);
        break;
      case GaroSwitchKind::CHARGE_ENABLE:
        this->parent_->request_charge_enable(value);
        break;
    }
  }

 private:
  GaroSwitchKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
