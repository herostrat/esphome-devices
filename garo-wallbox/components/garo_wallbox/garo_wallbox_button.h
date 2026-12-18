#pragma once

#include "esphome/components/button/button.h"
#include "esphome/core/component.h"
#include "garo_wallbox.h"

namespace esphome {
namespace garo_wallbox {

// Clear-inhibit latch acknowledgement; sends nothing to the wallbox itself.
class GaroWallboxButton : public button::Button,
                          public Parented<GaroWallboxHub> {
 public:
  explicit GaroWallboxButton(GaroButtonKind kind) : kind_(kind) {}
  GaroButtonKind kind() const { return kind_; }

  void press_action() override {
    if (this->parent_ != nullptr) {
      this->parent_->request_clear_inhibit();
    }
  }

 private:
  GaroButtonKind kind_;
};

}  // namespace garo_wallbox
}  // namespace esphome
