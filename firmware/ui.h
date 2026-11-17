#pragma once

#include <stdint.h>

struct UiStatus {
  bool bleConnected;
  bool fusionActive;
  uint16_t batteryMv;
  float rollDeg;
  float pitchDeg;
  float yawDeg;
};

bool ui_init();
void ui_update(const UiStatus &status);
void ui_tick();
void ui_blank();
