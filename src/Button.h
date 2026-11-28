/*
 * Button - a momentary push button wired to GND.
 *
 * The other side of the button goes to GND, so a pressed button reads LOW.
 * We use the internal pull-up, so an open button reads HIGH.
 *
 * Call update() once per loop; then isPressed() / justPressed() /
 * justReleased() report the state and the edges.
 */
#pragma once

#include "DigitalPin.h"

class Button {
public:
  Button(const DigitalPin &pin, const char *name)
    : pin_(pin), name_(name), pressed_(false), prev_(false) {}

  void begin() { pin_.beginInputPullup(); }

  // Read the line and remember the previous state (for edge detection).
  void update() {
    prev_    = pressed_;
    pressed_ = !pin_.read();   // active low: LOW = pressed
  }

  bool isPressed()    const { return pressed_; }
  bool justPressed()  const { return pressed_ && !prev_; }
  bool justReleased() const { return !pressed_ && prev_; }
  const char *name()  const { return name_; }

private:
  DigitalPin  pin_;
  const char *name_;
  bool        pressed_;
  bool        prev_;
};
