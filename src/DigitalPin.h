/*
 * DigitalPin - one digital line on the CjBoFu1 board.
 *
 * A line can be either:
 *   - a normal Arduino pin (digitalRead / digitalWrite), or
 *   - a raw SAM3X PIO line (used for PA5 and PC11, which the Arduino Due
 *     core does NOT break out to a pin number).
 *
 * The rest of the code (Button, RgbLed) does not need to know which kind
 * it is - it just calls read() / write().
 */
#pragma once

#include <Arduino.h>

class DigitalPin {
public:
  // Normal Arduino pin, e.g. DigitalPin(32).
  DigitalPin(uint8_t arduinoPin)
    : port_(nullptr), mask_(0), arduinoPin_(arduinoPin) {}

  // Raw PIO line, e.g. DigitalPin(PIOA, PIO_PA5).
  DigitalPin(Pio *port, uint32_t mask)
    : port_(port), mask_(mask), arduinoPin_(0) {}

  void beginInputPullup() const {
    if (port_) {
      port_->PIO_PER  = mask_;   // pin controlled by the PIO block
      port_->PIO_ODR  = mask_;   // input
      port_->PIO_PUER = mask_;   // enable internal pull-up
    } else {
      pinMode(arduinoPin_, INPUT_PULLUP);
    }
  }

  void beginOutput() const {
    if (port_) {
      port_->PIO_PER  = mask_;   // pin controlled by the PIO block
      port_->PIO_OER  = mask_;   // output
      port_->PIO_CODR = mask_;   // start LOW
    } else {
      pinMode(arduinoPin_, OUTPUT);
      digitalWrite(arduinoPin_, LOW);
    }
  }

  // Raw level of the line: true = HIGH.
  bool read() const {
    if (port_) return (port_->PIO_PDSR & mask_) != 0;
    return digitalRead(arduinoPin_) == HIGH;
  }

  void write(bool high) const {
    if (port_) {
      if (high) port_->PIO_SODR = mask_;
      else      port_->PIO_CODR = mask_;
    } else {
      digitalWrite(arduinoPin_, high ? HIGH : LOW);
    }
  }

private:
  Pio     *port_;        // nullptr => use arduinoPin_ instead
  uint32_t mask_;        // PIO bit mask (only used when port_ != nullptr)
  uint8_t  arduinoPin_;  // Arduino pin number (only used when port_ == nullptr)
};
