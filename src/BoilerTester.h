/*
 * BoilerTester - MODBUS test client for the BoilerNode
 * (the boiler controller made from a VoltieMeter, STM32F103).
 *
 * BoilerNode protocol (slave 0x0C, 9600 baud, parity from its EEPROM):
 *   FC04 input registers:
 *     0 = DEVICE_ID   (bank << 8) | 0x0C
 *     1 = FW_VERSION  (e.g. 102)
 *     2 = temperature int16, x10 degC (PT100)
 *     3 = status bits:
 *           bit0 PT100 ok        bit1 source = SOLAR    bit2 power relay on
 *           bit3 power relay stuck (current while off)
 *           bit4 transfer GRID feedback   bit5 transfer SOLAR feedback
 *           bit6 transfer position mismatch
 *     4 = raw PT100 ADC (0..4095)
 *     5 = boiler current, mA   (older FW has only regs 0..3)
 *   FC01 / FC05 coils:
 *     0 = source select (0 = GRID, 1 = SOLAR)
 *     1 = heating enable (power relay allowed)
 *
 * Everything here is non-blocking: update() is called from loop() and runs
 * one MODBUS transaction at a time through ModbusMaster.
 *
 * Jobs, in priority order: pending coil write > manual (raw) request >
 * self-test step > parity detect step > cyclic poll (input regs + coils).
 */
#pragma once

#include <Arduino.h>
#include "ModbusMaster.h"

// Status bits of input register 3.
enum BoilerStatusBit : uint16_t {
  BST_SENSOR_OK  = 0x0001,
  BST_SRC_SOLAR  = 0x0002,
  BST_POWER_ON   = 0x0004,
  BST_STUCK      = 0x0008,
  BST_FB_GRID    = 0x0010,
  BST_FB_SOLAR   = 0x0020,
  BST_MISMATCH   = 0x0040,
};

struct BoilerData {
  bool     valid      = false;   // at least one good read
  bool     ok         = false;   // last poll cycle was good
  uint16_t devId      = 0;       // input reg 0
  uint16_t fw         = 0;       // input reg 1
  int16_t  tempX10    = 0;       // input reg 2
  uint16_t status     = 0;       // input reg 3
  uint16_t pt100Raw   = 0;       // input reg 4
  uint16_t currentmA  = 0;       // input reg 5
  uint8_t  regCount   = 6;       // 6 (new FW) or 4 (old FW)
  bool     coilsValid = false;
  bool     coilSource = false;   // coil 0: false = GRID, true = SOLAR
  bool     coilHeat   = false;   // coil 1: heating enable
  uint32_t lastOkMs   = 0;
  uint32_t respMs     = 0;       // response time of the last good read
};

struct CommStats {
  uint32_t ok = 0, timeout = 0, crc = 0, exc = 0, other = 0;
  uint32_t errors() const { return timeout + crc + exc + other; }
};

class BoilerTester {
public:
  BoilerTester(ModbusMaster &mb, Print &log);

  void update();                       // call often from loop()

  // ---- settings ----
  void    setSlave(uint8_t id)         { slave_ = id; }
  uint8_t slave() const                { return slave_; }
  void    setPolling(bool on)          { polling_ = on; }
  bool    polling() const              { return polling_; }
  void    setInterval(uint16_t ms)     { intervalMs_ = ms; }
  uint16_t interval() const            { return intervalMs_; }
  void    setVerbose(bool on)          { verbose_ = on; }
  bool    verbose() const              { return verbose_; }

  // ---- commands (queued, run by update()) ----
  void writeSource(bool solar);        // coil 0
  void writeHeat(bool on);             // coil 1
  bool manual(uint8_t fc, uint16_t addr, uint16_t countOrValue); // raw request
  void startSelfTest();
  void startParityDetect();
  void clearStats()                    { stats_ = CommStats(); mb_.clearJunk(); }

  bool testRunning() const             { return testStep_ >= 0; }
  bool detectRunning() const           { return detectStep_ >= 0; }
  // Result of the last self-test: -1 none yet, else number of failed steps.
  int  lastTestFails() const           { return lastTestFails_; }
  uint8_t lastTestSteps() const        { return lastTestSteps_; }

  const BoilerData &data()  const      { return data_; }
  const CommStats  &stats() const      { return stats_; }
  int  lastResult() const              { return lastResult_; }
  uint8_t lastException() const        { return lastExc_; }

  void printData(Print &out) const;    // full decoded dump

private:
  enum Job { J_NONE, J_POLL_INPUT, J_POLL_COILS, J_WRITE_COIL, J_MANUAL, J_TEST, J_DETECT };

  void startNextJob();
  void handleDone();
  void countResult(int rc);
  void dumpFrames(int rc);
  void decodeInput(const uint16_t *r, uint8_t n);
  void checkTransfer();

  // self-test helpers
  bool startTestStep();
  void finishTestStep(int rc);
  // parity detect helpers
  bool startDetectStep();
  void finishDetectStep(int rc);

  ModbusMaster &mb_;
  Print        &log_;

  uint8_t  slave_;
  bool     polling_;
  uint16_t intervalMs_;
  bool     verbose_;

  Job      job_;
  uint32_t lastCycleMs_;
  bool     coilsDue_;               // after the input read, read the coils too

  // pending coil write
  bool     wrPending_;
  uint8_t  wrCoil_;
  bool     wrValue_;

  // transfer switch check after a source change
  bool     xferCheck_;
  bool     xferWant_;
  uint32_t xferMs_;

  // manual request
  bool     manPending_;
  uint8_t  manFc_;
  uint16_t manAddr_, manCv_;

  // self-test
  int8_t   testStep_;               // -1 = not running
  uint8_t  testRepeat_;
  uint8_t  testRepeatErr_;
  uint8_t  testFails_;
  int      lastTestFails_;
  uint8_t  lastTestSteps_;

  // parity detect
  int8_t   detectStep_;             // -1 = not running
  UARTClass::UARTModes detectSaved_;
  bool     detectFound_;

  BoilerData data_;
  CommStats  stats_;
  int        lastResult_;
  uint8_t    lastExc_;
};
