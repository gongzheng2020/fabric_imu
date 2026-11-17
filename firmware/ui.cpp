#include "ui.h"

#include <stdio.h>
#include <string.h>

#include <lvgl.h>

#include "oled.h"

namespace {

constexpr lv_coord_t kDisplayWidth = 128;
constexpr lv_coord_t kDisplayHeight = 64;
constexpr uint8_t kDrawBufferRows = 8;
constexpr lv_coord_t kContentLeft = 8;
constexpr lv_coord_t kContentRight = 119;
constexpr lv_coord_t kHeaderY = 3;
constexpr lv_coord_t kHeaderDividerY = 17;
constexpr lv_coord_t kStatusY = 22;
constexpr lv_coord_t kContentDividerY = 34;
constexpr lv_coord_t kAttitudeLabelY = 39;
constexpr lv_coord_t kAttitudeValueY = 50;

enum class View : uint8_t {
  kDisconnected,
  kFusionOff,
  kAttitude,
};

lv_color_t drawBuffer[kDisplayWidth * kDrawBufferRows];
lv_disp_draw_buf_t displayDrawBuffer;
lv_disp_drv_t displayDriver;

lv_obj_t *disconnectedPage;
lv_obj_t *fusionOffPage;
lv_obj_t *attitudePage;
lv_obj_t *disconnectedBatteryLabel;
lv_obj_t *fusionOffBatteryLabel;
lv_obj_t *attitudeBatteryLabel;
lv_obj_t *rollLabel;
lv_obj_t *pitchLabel;
lv_obj_t *yawLabel;

char disconnectedBatteryText[16];
char fusionOffBatteryText[16];
char attitudeBatteryText[16];
char rollText[16];
char pitchText[16];
char yawText[16];
View visibleView = View::kDisconnected;

const lv_point_t kHeaderDividerPoints[] = {
    {kContentLeft, kHeaderDividerY},
    {kContentRight, kHeaderDividerY},
};
const lv_point_t kContentDividerPoints[] = {
    {kContentLeft, kContentDividerY},
    {kContentRight, kContentDividerY},
};
const lv_point_t kRollDividerPoints[] = {
    {42, kContentDividerY + 1},
    {42, kDisplayHeight - 1},
};
const lv_point_t kPitchDividerPoints[] = {
    {85, kContentDividerY + 1},
    {85, kDisplayHeight - 1},
};

void configurePage(lv_obj_t *page) {
  lv_obj_set_size(page, kDisplayWidth, kDisplayHeight);
  lv_obj_align(page, LV_ALIGN_TOP_LEFT, 0, 0);
  lv_obj_set_style_bg_opa(page, LV_OPA_TRANSP, LV_PART_MAIN);
  lv_obj_set_style_border_width(page, 0, LV_PART_MAIN);
  lv_obj_set_style_radius(page, 0, LV_PART_MAIN);
  lv_obj_set_style_pad_all(page, 0, LV_PART_MAIN);
  lv_obj_clear_flag(page, LV_OBJ_FLAG_SCROLLABLE);
}

lv_obj_t *createLabel(lv_obj_t *parent, const char *text,
                      const lv_font_t *font = &lv_font_montserrat_10) {
  lv_obj_t *label = lv_label_create(parent);
  lv_label_set_text(label, text);
  lv_obj_set_style_text_color(label, lv_color_white(), LV_PART_MAIN);
  lv_obj_set_style_text_font(label, font, LV_PART_MAIN);
  return label;
}

void alignLabel(lv_obj_t *label, lv_align_t align, lv_coord_t x, lv_coord_t y) {
  lv_obj_align(label, align, x, y);
}

void createLine(lv_obj_t *parent, const lv_point_t points[], uint16_t pointCount) {
  lv_obj_t *line = lv_line_create(parent);
  lv_line_set_points(line, points, pointCount);
  lv_obj_set_style_line_color(line, lv_color_white(), LV_PART_MAIN);
  lv_obj_set_style_line_width(line, 1, LV_PART_MAIN);
}

lv_obj_t *createPage(lv_obj_t *screen, lv_obj_t **batteryLabel) {
  lv_obj_t *page = lv_obj_create(screen);
  configurePage(page);

  lv_obj_t *deviceName = createLabel(page, "ESP32-IMU");
  alignLabel(deviceName, LV_ALIGN_TOP_LEFT, kContentLeft, kHeaderY);
  *batteryLabel = createLabel(page, "--.-- V");
  alignLabel(*batteryLabel, LV_ALIGN_TOP_RIGHT, -kContentLeft, kHeaderY);
  createLine(page, kHeaderDividerPoints, 2);
  return page;
}

void createDisconnectedPage(lv_obj_t *screen) {
  disconnectedPage = createPage(screen, &disconnectedBatteryLabel);
  lv_obj_t *status = createLabel(disconnectedPage, "BLE Disconnected");
  alignLabel(status, LV_ALIGN_TOP_MID, 0, 36);
}

void createFusionOffPage(lv_obj_t *screen) {
  fusionOffPage = createPage(screen, &fusionOffBatteryLabel);
  lv_obj_t *status = createLabel(fusionOffPage, "BLE Connected");
  alignLabel(status, LV_ALIGN_TOP_MID, 0, kStatusY);
  createLine(fusionOffPage, kContentDividerPoints, 2);
  lv_obj_t *fusion = createLabel(fusionOffPage, "FUSION OFF");
  alignLabel(fusion, LV_ALIGN_TOP_MID, 0, 45);
  lv_obj_add_flag(fusionOffPage, LV_OBJ_FLAG_HIDDEN);
}

void createAttitudePage(lv_obj_t *screen) {
  attitudePage = createPage(screen, &attitudeBatteryLabel);
  lv_obj_t *status = createLabel(attitudePage, "BLE Connected");
  alignLabel(status, LV_ALIGN_TOP_MID, 0, kStatusY);
  createLine(attitudePage, kContentDividerPoints, 2);
  createLine(attitudePage, kRollDividerPoints, 2);
  createLine(attitudePage, kPitchDividerPoints, 2);

  lv_obj_t *rollTitle = createLabel(attitudePage, "ROLL");
  alignLabel(rollTitle, LV_ALIGN_TOP_MID, -43, kAttitudeLabelY);
  lv_obj_t *pitchTitle = createLabel(attitudePage, "PITCH");
  alignLabel(pitchTitle, LV_ALIGN_TOP_MID, 0, kAttitudeLabelY);
  lv_obj_t *yawTitle = createLabel(attitudePage, "YAW");
  alignLabel(yawTitle, LV_ALIGN_TOP_MID, 43, kAttitudeLabelY);

  rollLabel = createLabel(attitudePage, "--.-", &lv_font_montserrat_12);
  alignLabel(rollLabel, LV_ALIGN_TOP_MID, -43, kAttitudeValueY);
  pitchLabel = createLabel(attitudePage, "--.-", &lv_font_montserrat_12);
  alignLabel(pitchLabel, LV_ALIGN_TOP_MID, 0, kAttitudeValueY);
  yawLabel = createLabel(attitudePage, "--.-", &lv_font_montserrat_12);
  alignLabel(yawLabel, LV_ALIGN_TOP_MID, 43, kAttitudeValueY);
  lv_obj_add_flag(attitudePage, LV_OBJ_FLAG_HIDDEN);
}

View viewForStatus(const UiStatus &status) {
  if (!status.bleConnected) {
    return View::kDisconnected;
  }
  return status.fusionActive ? View::kAttitude : View::kFusionOff;
}

void setVisibleView(View view) {
  lv_obj_add_flag(disconnectedPage, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_flag(fusionOffPage, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_flag(attitudePage, LV_OBJ_FLAG_HIDDEN);

  if (view == View::kDisconnected) {
    lv_obj_clear_flag(disconnectedPage, LV_OBJ_FLAG_HIDDEN);
  } else if (view == View::kFusionOff) {
    lv_obj_clear_flag(fusionOffPage, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_clear_flag(attitudePage, LV_OBJ_FLAG_HIDDEN);
  }
}

bool setLabelTextIfChanged(lv_obj_t *label, char *cachedText,
                           size_t cachedTextSize, const char *newText) {
  if (strncmp(cachedText, newText, cachedTextSize) == 0) {
    return false;
  }
  strncpy(cachedText, newText, cachedTextSize - 1);
  cachedText[cachedTextSize - 1] = '\0';
  lv_label_set_text(label, cachedText);
  return true;
}

}  // namespace

bool ui_init() {
  lv_init();
  if (!oled_init()) {
    return false;
  }

  lv_disp_draw_buf_init(&displayDrawBuffer, drawBuffer, nullptr,
                        kDisplayWidth * kDrawBufferRows);
  lv_disp_drv_init(&displayDriver);
  displayDriver.hor_res = kDisplayWidth;
  displayDriver.ver_res = kDisplayHeight;
  displayDriver.flush_cb = oled_lvgl_flush;
  displayDriver.draw_buf = &displayDrawBuffer;
  lv_disp_drv_register(&displayDriver);

  lv_obj_t *screen = lv_scr_act();
  lv_obj_set_style_bg_color(screen, lv_color_black(), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
  createDisconnectedPage(screen);
  createFusionOffPage(screen);
  createAttitudePage(screen);
  return true;
}

void ui_update(const UiStatus &status) {
  bool changed = false;

  const View nextView = viewForStatus(status);
  if (visibleView != nextView) {
    visibleView = nextView;
    setVisibleView(visibleView);
    changed = true;
  }

  char text[20];
  const unsigned long batteryCentivolts =
      static_cast<unsigned long>((status.batteryMv + 5U) / 10U);
  snprintf(text, sizeof(text), "%lu.%02lu V", batteryCentivolts / 100U,
           batteryCentivolts % 100U);
  if (nextView == View::kDisconnected) {
    changed |= setLabelTextIfChanged(disconnectedBatteryLabel,
                                     disconnectedBatteryText,
                                     sizeof(disconnectedBatteryText), text);
  } else if (nextView == View::kFusionOff) {
    changed |= setLabelTextIfChanged(fusionOffBatteryLabel, fusionOffBatteryText,
                                     sizeof(fusionOffBatteryText), text);
  } else {
    changed |= setLabelTextIfChanged(attitudeBatteryLabel, attitudeBatteryText,
                                     sizeof(attitudeBatteryText), text);
  }

  if (nextView == View::kAttitude) {
    snprintf(text, sizeof(text), "%.1f", static_cast<double>(status.rollDeg));
    changed |= setLabelTextIfChanged(rollLabel, rollText, sizeof(rollText), text);
    snprintf(text, sizeof(text), "%.1f", static_cast<double>(status.pitchDeg));
    changed |= setLabelTextIfChanged(pitchLabel, pitchText, sizeof(pitchText), text);
    snprintf(text, sizeof(text), "%.1f", static_cast<double>(status.yawDeg));
    changed |= setLabelTextIfChanged(yawLabel, yawText, sizeof(yawText), text);
  }

  if (changed) {
    lv_refr_now(nullptr);
  }
}

void ui_tick() {
  lv_timer_handler();
}

void ui_blank() {
  oled_clear();
}
