#include "RgbLed.h"

void RgbLed::begin() {
  red_.beginOutput();
  green_.beginOutput();
  blue_.beginOutput();
  off();
}

void RgbLed::set(bool r, bool g, bool b) {
  red_.write(r);
  green_.write(g);
  blue_.write(b);
}
