#include "Console.h"
#include <stdlib.h>
#include <string.h>

Console::Console(Stream &io, ModbusMaster &mb, BoilerTester &boiler)
  : io_(io), mb_(mb), boiler_(boiler), len_(0) {}

void Console::begin() {
  printHelp();
  prompt();
}

void Console::printHelp() {
  io_.println();
  io_.println(F("=== CjBoFu1 MODBUS tester - BoilerNode ==="));
  io_.println(F("  h                  this help"));
  io_.println(F("  p                  print the last BoilerNode data"));
  io_.println(F("  t                  self-test (non-destructive)"));
  io_.println(F("  src g|s            coil 0: transfer switch GRID / SOLAR"));
  io_.println(F("  heat 0|1           coil 1: heating enable (power relay)"));
  io_.println(F("  poll 0|1           stop / start the cyclic poll"));
  io_.println(F("  i <ms>             poll interval (default 1000)"));
  io_.println(F("  id <n>             slave id (default 12 = 0x0C, 0x.. ok)"));
  io_.println(F("  c <baud> <N|E|O>   serial setting of the RS485 port"));
  io_.println(F("  a                  auto-detect parity (8N1/8E1/8O1)"));
  io_.println(F("  to <ms>            response timeout (default 300)"));
  io_.println(F("  v 0|1              hex dump of every frame off / on"));
  io_.println(F("  x                  clear the comm counters"));
  io_.println(F("  -- raw requests to the current slave --"));
  io_.println(F("  r <fc> <addr> <n>  read: fc 1 coils, 3 holding, 4 input"));
  io_.println(F("  wc <coil> <0|1>    FC05 write single coil"));
  io_.println(F("  w <reg> <val>      FC06 write holding register"));
  io_.println(F("     WARNING: holding 23 = parity of the slave (0 N,1 E,2 O)"));
  io_.println(F("  -- buttons --"));
  io_.println(F("  S1 source GRID/SOLAR  S2 heat enable  S3 poll on/off"));
  io_.println(F("  S4 self-test  S5 parity detect  S8 clear counters"));
  io_.print  (F("  now: slave 0x")); io_.print(boiler_.slave(), HEX);
  io_.print(F(", ")); io_.print(mb_.baud()); io_.print(F(" 8")); io_.print(mb_.parityChar());
  io_.print(F("1, timeout ")); io_.print(mb_.timeout());
  io_.print(F(" ms, poll ")); io_.print(boiler_.polling() ? F("on ") : F("off "));
  io_.print(boiler_.interval()); io_.println(F(" ms"));
}

void Console::update() {
  while (io_.available()) {
    char c = io_.read();
    if (c == '\r' || c == '\n') {
      if (len_ == 0) continue;               // empty line, or the LF of CRLF
      buf_[len_] = 0;
      io_.println();
      execute(buf_);
      len_ = 0;
      prompt();
    } else if (c == 8 || c == 127) {         // backspace
      if (len_) { len_--; io_.print(F("\b \b")); }
    } else if (len_ < sizeof(buf_) - 1) {
      buf_[len_++] = c;
      io_.print(c);                          // echo
    }
  }
}

// strtol with base 0: accepts 12, 0x0C, 014
static long num(const char *s) { return s ? strtol(s, nullptr, 0) : 0; }

void Console::execute(char *line) {
  char *cmd = strtok(line, " \t");
  char *a1  = strtok(nullptr, " \t");
  char *a2  = strtok(nullptr, " \t");
  char *a3  = strtok(nullptr, " \t");
  if (!cmd) return;

  if (!strcmp(cmd, "h") || !strcmp(cmd, "?")) { printHelp(); return; }
  if (!strcmp(cmd, "p")) { boiler_.printData(io_); return; }
  if (!strcmp(cmd, "t")) { boiler_.startSelfTest(); return; }
  if (!strcmp(cmd, "a")) { boiler_.startParityDetect(); return; }
  if (!strcmp(cmd, "x")) { boiler_.clearStats(); io_.println(F("counters cleared")); return; }

  if (!strcmp(cmd, "src") && a1) {
    bool solar = (a1[0] == 's' || a1[0] == 'S' || a1[0] == '1');
    boiler_.writeSource(solar);
    io_.print(F("source -> ")); io_.println(solar ? F("SOLAR") : F("GRID"));
    return;
  }
  if (!strcmp(cmd, "heat") && a1) {
    bool on = num(a1) != 0;
    boiler_.writeHeat(on);
    io_.print(F("heat enable -> ")); io_.println(on ? 1 : 0);
    return;
  }
  if (!strcmp(cmd, "poll") && a1) {
    boiler_.setPolling(num(a1) != 0);
    io_.print(F("poll ")); io_.println(boiler_.polling() ? F("on") : F("off"));
    return;
  }
  if (!strcmp(cmd, "i") && a1) {
    long ms = num(a1);
    if (ms < 50) ms = 50;
    boiler_.setInterval((uint16_t)ms);
    io_.print(F("interval ")); io_.print(ms); io_.println(F(" ms"));
    return;
  }
  if (!strcmp(cmd, "id") && a1) {
    long id = num(a1);
    if (id < 1 || id > 247) { io_.println(F("id must be 1..247")); return; }
    boiler_.setSlave((uint8_t)id);
    io_.print(F("slave 0x")); io_.println(id, HEX);
    return;
  }
  if (!strcmp(cmd, "to") && a1) {
    long ms = num(a1);
    if (ms < 20) ms = 20;
    mb_.setTimeout((uint16_t)ms);
    io_.print(F("timeout ")); io_.print(ms); io_.println(F(" ms"));
    return;
  }
  if (!strcmp(cmd, "v") && a1) {
    boiler_.setVerbose(num(a1) != 0);
    io_.print(F("hex dump ")); io_.println(boiler_.verbose() ? F("on") : F("off"));
    return;
  }
  if (!strcmp(cmd, "c") && a1) {
    long baud = num(a1);
    char p = a2 ? (char)toupper(a2[0]) : 'N';
    UARTClass::UARTModes m = (p == 'E') ? SERIAL_8E1 : (p == 'O') ? SERIAL_8O1 : SERIAL_8N1;
    if (baud < 1200 || baud > 115200) { io_.println(F("baud 1200..115200")); return; }
    if (!mb_.isIdle()) { io_.println(F("bus busy, try again")); return; }
    mb_.setConfig((uint32_t)baud, m);
    io_.print(F("RS485 ")); io_.print(baud); io_.print(F(" 8")); io_.print(mb_.parityChar()); io_.println('1');
    return;
  }
  if (!strcmp(cmd, "r") && a1 && a2 && a3) {
    if (!boiler_.manual((uint8_t)num(a1), (uint16_t)num(a2), (uint16_t)num(a3)))
      io_.println(F("fc must be 1, 3 or 4 (or a request is pending)"));
    return;
  }
  if (!strcmp(cmd, "wc") && a1 && a2) {
    if (!boiler_.manual(5, (uint16_t)num(a1), num(a2) ? 1 : 0)) io_.println(F("request pending"));
    return;
  }
  if (!strcmp(cmd, "w") && a1 && a2) {
    if (!boiler_.manual(6, (uint16_t)num(a1), (uint16_t)num(a2))) io_.println(F("request pending"));
    return;
  }
  io_.println(F("unknown command, 'h' = help"));
}
