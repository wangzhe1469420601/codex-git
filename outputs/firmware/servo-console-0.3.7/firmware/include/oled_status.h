// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Wire.h>
#include <stdio.h>
#include "controller.h"
#include "firmware_version.h"
#include "glcdfont.h"

namespace roarm_display {
// RoArm-M2: SSD1306 128x32, address 0x3c, SDA 32, SCL 33.
// The display consumes cached controller samples only. It never queries or
// writes the servo bus. Each tick performs at most one bounded I2C transfer.
class OledStatus {
 public:
  void begin() {
    if (started_) return;
    started_ = true;
    if (!Wire.begin(32, 33, 400000)) { error_ = "i2c_init_failed"; return; }
    Wire.setTimeOut(5);
    const uint8_t init[] = {
      0xae, 0xd5, 0x80, 0xa8, 0x1f, 0xd3, 0x00, 0x40,
      0x8d, 0x14, 0x20, 0x00, 0xa1, 0xc8, 0xda, 0x02,
      0x81, 0x8f, 0xd9, 0xf1, 0xdb, 0x40, 0xa4, 0xa6, 0x2e
    };
    healthy_ = true;
    if (!send(0x00, init, sizeof(init))) return;
    last_render_ = millis() - 1000U;
  }

  void tick(const roarm_control::Controller& control) {
    if (!healthy_) return;
    if (phase_ == Phase::Idle) {
      if (uint32_t(millis() - last_render_) < 1000U) return;
      render(control);
      last_render_ = millis();
      const uint8_t address[] = {0x21, 0, 127, 0x22, 0, 3};
      if (!send(0x00, address, sizeof(address))) return;
      offset_ = 0;
      phase_ = Phase::Pixels;
      return;
    }
    if (phase_ == Phase::Pixels) {
      if (!send(0x40, pixels_ + offset_, 16)) return;
      offset_ += 16;
      if (offset_ == sizeof(pixels_)) {
        if (!lit_) phase_ = Phase::TurnOn;
        else complete();
      }
      return;
    }
    const uint8_t on = 0xaf;
    if (!send(0x00, &on, 1)) return;
    lit_ = true;
    complete();
  }

  const char* status() const { return !healthy_ ? "unavailable" : lit_ ? "ready" : "initializing"; }
  const char* error() const { return error_; }
  uint32_t frames() const { return frames_; }
  uint32_t lastFrameMs() const { return last_frame_; }

 private:
  enum class Phase { Idle, Pixels, TurnOn };
  Phase phase_ = Phase::Idle;
  bool started_ = false, healthy_ = false, lit_ = false;
  const char* error_ = "not_initialized";
  uint8_t pixels_[512] = {};
  size_t offset_ = 0;
  uint32_t last_render_ = 0, last_frame_ = 0, frames_ = 0;

  bool send(uint8_t kind, const uint8_t* data, size_t size) {
    Wire.beginTransmission(0x3c);
    const bool buffered = Wire.write(kind) == 1 && Wire.write(data, size) == size;
    const uint8_t result = Wire.endTransmission();
    if (!buffered || result != 0) {
      healthy_ = false;
      error_ = "i2c_write_failed";
      return false; // Latch failure; no retry loop or servo-state change.
    }
    error_ = "none";
    return true;
  }

  void complete() {
    ++frames_;
    last_frame_ = millis();
    phase_ = Phase::Idle;
  }

  void line(unsigned row, const char* text) {
    for (unsigned col = 0; col < 21 && text[col]; ++col) {
      unsigned ch = static_cast<unsigned char>(text[col]);
      if (ch < 32 || ch > 126) ch = '?';
      for (unsigned x = 0; x < 5; ++x) pixels_[row * 128 + col * 6 + x] = font[ch * 5 + x];
    }
  }

  void render(const roarm_control::Controller& control) {
    memset(pixels_, 0, sizeof(pixels_));
    char title[24];
    snprintf(title, sizeof(title), "RoArm-M2 v%s", roarm_control::VERSION);
    line(0, title);
    line(1, control.is("fault") ? "FAULT - CHECK PC" :
            control.is("waiting_power") ? "WAITING FOR SERVOS" :
            control.is("released") ? "TORQUE RELEASED" :
            control.is("moving") ? "MOVING" :
            control.paused ? "PAUSED" : "READY");
    bool fresh = control.valid;
    int low = 255, high = 0, torque = 0;
    if (fresh) {
      for (int i = 0; i < roarm_control::COUNT; ++i) {
        const auto& sample = control.samples[i];
        if (uint32_t(millis() - sample.at) > 2000U) fresh = false;
        if (sample.voltage < low) low = sample.voltage;
        if (sample.voltage > high) high = sample.voltage;
        torque += sample.torque == 1;
      }
    }
    char telemetry[40];
    if (fresh) {
      snprintf(telemetry, sizeof(telemetry), "%d.%d-%d.%dV TQ:%d/6", low/10, low%10, high/10, high%10, torque);
      line(2, telemetry);
    } else line(2, control.valid ? "Feedback stale" : "Feedback unavailable");
    // Page through long reasons instead of silently truncating the fault.
    const size_t length = strlen(control.reason);
    const size_t pages = length ? (length + 20) / 21 : 1;
    line(3, control.reason + ((millis() / 2000U) % pages) * 21);
  }
};
}
