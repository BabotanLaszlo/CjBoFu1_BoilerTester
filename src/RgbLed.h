/*
 * RgbLed - the D3 RGB LED (common cathode).
 *
 * Common cathode means a color channel lights when its pin is driven HIGH.
 * Each channel is a DigitalPin, so a channel can be a normal Arduino pin
 * or a raw PIO line (the RED channel is PC11, driven via PIO).
 */
#pragma once

#include "DigitalPin.h"

// A named on/off color (which of the three channels are on).
struct RgbColor {
  const char *name;
  bool r, g, b;
};

class RgbLed {
public:
  RgbLed(const DigitalPin &red, const DigitalPin &green, const DigitalPin &blue)
    : red_(red), green_(green), blue_(blue) {}

  void begin();
  void set(bool r, bool g, bool b);
  void set(const RgbColor &c) { set(c.r, c.g, c.b); }
  void off() { set(false, false, false); }

private:
  DigitalPin red_;
  DigitalPin green_;
  DigitalPin blue_;
};
