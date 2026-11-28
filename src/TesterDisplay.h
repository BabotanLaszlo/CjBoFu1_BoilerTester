/*
 * TesterDisplay - the U8 1.8" ST7735 TFT (160 x 128, landscape) showing the
 * live BoilerNode data. Each text line is redrawn only when its text changes,
 * with a solid background, so there is no flicker.
 *
 * Uses hardware SPI (Arduino Due SPI0). CS = D10, DC/RS = D44, RST = D3.
 */
#pragma once

#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

class TesterDisplay {
public:
  static const uint8_t LINES = 12;     // 12 lines x 10 px fits 128 px
  static const uint8_t COLS  = 26;     // 160 px / 6 px per char

  TesterDisplay(uint8_t cs, uint8_t dc, uint8_t rst);

  void begin();
  void clear();                        // black screen, forget all lines
  // Set line n (0..LINES-1). Redraws only if text or color changed.
  void line(uint8_t n, uint16_t color, const char *text);

private:
  Adafruit_ST7735 tft_;
  char     text_[LINES][COLS + 1];
  uint16_t color_[LINES];
};
