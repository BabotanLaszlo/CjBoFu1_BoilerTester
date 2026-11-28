/*
 * Console - line-based command console on the Native USB port (SerialUSB).
 *
 * Non-blocking: update() reads the characters that are already there and
 * runs a command when a line ends (CR, LF or CRLF all work).
 * Note: the host must assert DTR, or the Due drops the USB output.
 */
#pragma once

#include <Arduino.h>
#include "ModbusMaster.h"
#include "BoilerTester.h"

class Console {
public:
  Console(Stream &io, ModbusMaster &mb, BoilerTester &boiler);

  void begin();
  void update();
  void printHelp();

private:
  void execute(char *line);
  void prompt() { io_.print(F("> ")); }

  Stream       &io_;
  ModbusMaster &mb_;
  BoilerTester &boiler_;
  char          buf_[64];
  uint8_t       len_;
};
