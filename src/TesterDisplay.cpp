#include "TesterDisplay.h"

TesterDisplay::TesterDisplay(uint8_t cs, uint8_t dc, uint8_t rst)
  : tft_(cs, dc, rst) {
  for (uint8_t i = 0; i < LINES; i++) { text_[i][0] = 0; color_[i] = 0; }
}

void TesterDisplay::begin() {
  // If colors look wrong or the image is shifted, try INITR_GREENTAB / REDTAB.
  tft_.initR(INITR_BLACKTAB);
  tft_.setRotation(1);          // landscape (160 x 128)
  tft_.setTextSize(1);
  clear();
}

void TesterDisplay::clear() {
  tft_.fillScreen(ST7735_BLACK);
  for (uint8_t i = 0; i < LINES; i++) { text_[i][0] = 0; color_[i] = 0; }
}

void TesterDisplay::line(uint8_t n, uint16_t color, const char *text) {
  if (n >= LINES) return;
  char buf[COLS + 1];
  // Pad to the full width, so a shorter text overwrites the old one.
  snprintf(buf, sizeof(buf), "%-26.26s", text);
  if (color == color_[n] && strcmp(buf, text_[n]) == 0) return;
  strcpy(text_[n], buf);
  color_[n] = color;
  tft_.setTextColor(color, ST7735_BLACK);
  tft_.setCursor(2, 1 + n * 10);
  tft_.print(buf);
}
