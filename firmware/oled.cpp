#include "oled.h"

#include <Arduino.h>
#include <string.h>

namespace {

constexpr uint8_t kSclPin = 4;
constexpr uint8_t kSdaPin = 5;
constexpr uint8_t kAddress = 0x3C;
constexpr uint8_t kWidth = 128;
constexpr uint8_t kHeight = 64;
constexpr uint8_t kPageCount = kHeight / 8;
constexpr uint16_t kI2cHalfPeriodUs = 5;

uint8_t framebuffer[kWidth * kHeight / 8] = {};
bool oledAvailable = false;
uint8_t dirtyPages = 0;

void i2cDelay() {
  delayMicroseconds(kI2cHalfPeriodUs);
}

void sclLow() {
  pinMode(kSclPin, OUTPUT);
  digitalWrite(kSclPin, LOW);
}

void sclRelease() {
  pinMode(kSclPin, INPUT_PULLUP);
}

void sdaLow() {
  pinMode(kSdaPin, OUTPUT);
  digitalWrite(kSdaPin, LOW);
}

void sdaRelease() {
  pinMode(kSdaPin, INPUT_PULLUP);
}

void i2cStart() {
  sdaRelease();
  sclRelease();
  i2cDelay();
  sdaLow();
  i2cDelay();
  sclLow();
}

void i2cStop() {
  sdaLow();
  i2cDelay();
  sclRelease();
  i2cDelay();
  sdaRelease();
  i2cDelay();
}

bool i2cWriteByte(uint8_t value) {
  for (uint8_t bit = 0; bit < 8; ++bit) {
    if ((value & 0x80U) == 0) {
      sdaLow();
    } else {
      sdaRelease();
    }
    i2cDelay();
    sclRelease();
    i2cDelay();
    sclLow();
    value <<= 1;
  }

  sdaRelease();
  i2cDelay();
  sclRelease();
  i2cDelay();
  const bool acknowledged = digitalRead(kSdaPin) == LOW;
  sclLow();
  return acknowledged;
}

bool writeBytes(uint8_t control, const uint8_t *data, size_t length) {
  i2cStart();
  bool ok = i2cWriteByte(kAddress << 1);
  ok = ok && i2cWriteByte(control);
  for (size_t index = 0; ok && index < length; ++index) {
    ok = i2cWriteByte(data[index]);
  }
  i2cStop();
  return ok;
}

bool writeCommand(const uint8_t *command, size_t length) {
  return writeBytes(0x00, command, length);
}

bool sendDirtyPages() {
  if (!oledAvailable) {
    return false;
  }

  for (uint8_t page = 0; page < kPageCount; ++page) {
    if ((dirtyPages & (1U << page)) == 0) {
      continue;
    }
    const uint8_t pageWindow[] = {
        0x21, 0x00, static_cast<uint8_t>(kWidth - 1),
        0x22, page, page,
    };
    if (!writeCommand(pageWindow, sizeof(pageWindow)) ||
        !writeBytes(0x40, &framebuffer[page * kWidth], kWidth)) {
      oledAvailable = false;
      return false;
    }
  }
  dirtyPages = 0;
  return true;
}

void setPixel(uint8_t x, uint8_t y, bool on) {
  const size_t byteIndex = static_cast<size_t>(y / 8) * kWidth + x;
  const uint8_t mask = 1U << (y & 0x07U);
  if (on) {
    framebuffer[byteIndex] |= mask;
  } else {
    framebuffer[byteIndex] &= static_cast<uint8_t>(~mask);
  }
}

}  // namespace

bool oled_init() {
  pinMode(kSclPin, INPUT_PULLUP);
  pinMode(kSdaPin, INPUT_PULLUP);
  delay(10);

  const uint8_t initSequence[] = {
      0xAE,       // Display off.
      0xD5, 0x80, // Clock divide ratio and oscillator frequency.
      0xA8, 0x3F, // Multiplex ratio for 64 rows.
      0xD3, 0x00, // Display offset.
      0x40,       // Start line.
      0x8D, 0x14, // Enable the internal charge pump.
      0x20, 0x00, // Horizontal addressing mode.
      0xA1,       // Segment remap.
      0xC8,       // COM scan direction remap.
      0xDA, 0x12, // COM pins for 128x64.
      0x81, 0x7F, // Contrast.
      0xD9, 0xF1, // Pre-charge period.
      0xDB, 0x40, // VCOMH deselect level.
      0xA4,       // Resume RAM display.
      0xA6,       // Normal, non-inverted display.
      0x2E,       // Disable scrolling.
      0xAF,       // Display on.
  };

  oledAvailable = writeCommand(initSequence, sizeof(initSequence));
  if (!oledAvailable) {
    return false;
  }

  memset(framebuffer, 0, sizeof(framebuffer));
  dirtyPages = static_cast<uint8_t>((1U << kPageCount) - 1U);
  return sendDirtyPages();
}

void oled_lvgl_flush(lv_disp_drv_t *drv, const lv_area_t *area,
                     lv_color_t *color_p) {
  if (oledAvailable) {
    const int32_t sourceWidth = lv_area_get_width(area);
    for (int32_t y = area->y1; y <= area->y2; ++y) {
      for (int32_t x = area->x1; x <= area->x2; ++x) {
        const size_t sourceIndex =
            static_cast<size_t>(y - area->y1) * sourceWidth + (x - area->x1);
        if (x >= 0 && x < kWidth && y >= 0 && y < kHeight) {
          setPixel(static_cast<uint8_t>(x), static_cast<uint8_t>(y),
                   color_p[sourceIndex].full != 0);
          dirtyPages |= 1U << (y / 8);
        }
      }
    }

    if (lv_disp_flush_is_last(drv)) {
      sendDirtyPages();
    }
  }

  lv_disp_flush_ready(drv);
}

void oled_clear() {
  memset(framebuffer, 0, sizeof(framebuffer));
  dirtyPages = static_cast<uint8_t>((1U << kPageCount) - 1U);
  sendDirtyPages();
}
