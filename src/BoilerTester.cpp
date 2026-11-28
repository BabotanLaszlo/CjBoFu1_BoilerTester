#include "BoilerTester.h"

// Transfer switch: 500 ms pulse + 2000 ms settle in the BoilerNode, plus margin.
static const uint32_t XFER_CHECK_MS = 3500;

// ---------------------------------------------------------------------------
// Self-test step table (non-destructive: coil writes only rewrite the value
// the slave already has).
// ---------------------------------------------------------------------------
enum StepFlags : uint8_t {
  SF_LEN_REGS  = 0x01,   // count = data_.regCount (6 or 4)
  SF_ADDR_END  = 0x02,   // addr  = data_.regCount (first address past the map)
  SF_CHECK_ID  = 0x04,   // check reg0 low byte == slave id, decode the data
  SF_COIL0_VAL = 0x08,   // FC05 value = current coil 0
  SF_COIL1_VAL = 0x10,   // FC05 value = current coil 1
  SF_STORE_COILS = 0x20, // store the read coils into data_
};

struct TestStep {
  const char *name;
  uint8_t  fc;
  uint8_t  slaveOfs;     // 0 = own id, 1 = id + 1 (must stay silent)
  uint16_t addr;
  uint16_t cv;           // count or value
  int8_t   expect;       // ModbusMaster::Result we want
  uint8_t  exc;          // expected exception code (when expect = EXC)
  uint8_t  repeat;       // run this many times
  uint8_t  flags;
};

static const TestStep TEST_STEPS[] = {
  { "FC04 input regs (ID/FW)",   4, 0, 0, 0, ModbusMaster::OK,            0,  1, SF_LEN_REGS | SF_CHECK_ID },
  { "FC01 coils 0..1",           1, 0, 0, 2, ModbusMaster::OK,            0,  1, SF_STORE_COILS },
  { "FC04 reg 50 -> ex2",        4, 0, 50, 1, ModbusMaster::ERR_EXCEPTION, 2,  1, 0 },  // newer FW has diag regs 6..10
  { "FC01 coil 2 -> ex2",        1, 0, 2, 1, ModbusMaster::ERR_EXCEPTION, 2,  1, 0 },
  { "FC05 coil 2 -> ex2",        5, 0, 2, 0, ModbusMaster::ERR_EXCEPTION, 2,  1, 0 },
  { "FC05 coil0 rewrite same",   5, 0, 0, 0, ModbusMaster::OK,            0,  1, SF_COIL0_VAL },
  { "FC05 coil1 rewrite same",   5, 0, 1, 0, ModbusMaster::OK,            0,  1, SF_COIL1_VAL },
  { "FC03 holding reg 0",        3, 0, 0, 1, ModbusMaster::OK,            0,  1, 0 },
  { "other id (id+1) silent",    4, 1, 0, 1, ModbusMaster::ERR_TIMEOUT,   0,  1, 0 },
  { "FC04 burst x50",            4, 0, 0, 0, ModbusMaster::OK,            0, 50, SF_LEN_REGS },
};
static const uint8_t TEST_STEP_COUNT = sizeof(TEST_STEPS) / sizeof(TEST_STEPS[0]);

// Parity variants tried by the auto-detect (the BoilerNode keeps 9600 baud).
static const UARTClass::UARTModes DETECT_MODES[] = { SERIAL_8N1, SERIAL_8E1, SERIAL_8O1 };
static const char DETECT_NAMES[] = { 'N', 'E', 'O' };
static const uint8_t DETECT_COUNT = 3;

// ---------------------------------------------------------------------------

BoilerTester::BoilerTester(ModbusMaster &mb, Print &log)
  : mb_(mb), log_(log),
    slave_(0x0C), polling_(true), intervalMs_(1000), verbose_(false),
    job_(J_NONE), lastCycleMs_(0), coilsDue_(false),
    wrPending_(false), wrCoil_(0), wrValue_(false),
    xferCheck_(false), xferWant_(false), xferMs_(0),
    manPending_(false), manFc_(0), manAddr_(0), manCv_(0),
    testStep_(-1), testRepeat_(0), testRepeatErr_(0), testFails_(0),
    lastTestFails_(-1), lastTestSteps_(0),
    detectStep_(-1), detectSaved_(SERIAL_8N1), detectFound_(false),
    lastResult_(ModbusMaster::OK), lastExc_(0) {}

void BoilerTester::writeSource(bool solar) {
  wrPending_ = true; wrCoil_ = 0; wrValue_ = solar;
}

void BoilerTester::writeHeat(bool on) {
  wrPending_ = true; wrCoil_ = 1; wrValue_ = on;
}

bool BoilerTester::manual(uint8_t fc, uint16_t addr, uint16_t cv) {
  if (fc != 1 && fc != 3 && fc != 4 && fc != 5 && fc != 6) return false;
  if (manPending_) return false;
  manPending_ = true; manFc_ = fc; manAddr_ = addr; manCv_ = cv;
  return true;
}

void BoilerTester::startSelfTest() {
  if (testRunning() || detectRunning()) return;
  log_.println(F("--- SELF-TEST start ---"));
  testStep_ = 0; testRepeat_ = 0; testRepeatErr_ = 0; testFails_ = 0;
}

void BoilerTester::startParityDetect() {
  if (testRunning() || detectRunning()) return;
  log_.println(F("--- parity detect start (9600 baud) ---"));
  detectSaved_ = mb_.config();
  detectFound_ = false;
  detectStep_ = 0;
}

// ---------------------------------------------------------------------------

void BoilerTester::update() {
  if (mb_.isBusy()) return;
  if (mb_.isDone()) {
    handleDone();
    mb_.reset();
    job_ = J_NONE;
  }
  if (mb_.isIdle()) startNextJob();
}

void BoilerTester::startNextJob() {
  // 1. pending coil write
  if (wrPending_ && !testRunning() && !detectRunning()) {
    if (mb_.beginWriteCoil(slave_, wrCoil_, wrValue_)) {
      wrPending_ = false;
      job_ = J_WRITE_COIL;
    }
    return;
  }
  // 2. manual (raw) request
  if (manPending_ && !testRunning() && !detectRunning()) {
    bool ok = false;
    switch (manFc_) {
      case 1: ok = mb_.beginReadCoils(slave_, manAddr_, manCv_);    break;
      case 3: ok = mb_.beginReadHolding(slave_, manAddr_, manCv_);  break;
      case 4: ok = mb_.beginReadInput(slave_, manAddr_, manCv_);    break;
      case 5: ok = mb_.beginWriteCoil(slave_, manAddr_, manCv_ != 0); break;
      case 6: ok = mb_.beginWriteSingle(slave_, manAddr_, manCv_);  break;
    }
    manPending_ = false;
    if (ok) job_ = J_MANUAL;
    else log_.println(F("manual: bad arguments"));
    return;
  }
  // 3. self-test step
  if (testRunning()) { if (startTestStep()) job_ = J_TEST; return; }
  // 4. parity detect step
  if (detectRunning()) { if (startDetectStep()) job_ = J_DETECT; return; }
  // 5. cyclic poll: input regs, then coils
  if (coilsDue_) {
    coilsDue_ = false;
    if (mb_.beginReadCoils(slave_, 0, 2)) job_ = J_POLL_COILS;
    return;
  }
  if (polling_ && (lastCycleMs_ == 0 || millis() - lastCycleMs_ >= intervalMs_)) {
    lastCycleMs_ = millis();
    if (mb_.beginReadInput(slave_, 0, data_.regCount)) job_ = J_POLL_INPUT;
  }
}

void BoilerTester::countResult(int rc) {
  switch (rc) {
    case ModbusMaster::OK:            stats_.ok++;      break;
    case ModbusMaster::ERR_TIMEOUT:   stats_.timeout++; break;
    case ModbusMaster::ERR_CRC:       stats_.crc++;     break;
    case ModbusMaster::ERR_EXCEPTION: stats_.exc++;     break;
    default:                          stats_.other++;   break;
  }
  lastResult_ = rc;
  lastExc_ = mb_.lastException();
}

void BoilerTester::dumpFrames(int rc) {
  if (!verbose_) return;
  log_.print(F("  TX:"));
  for (uint8_t i = 0; i < mb_.txLen(); i++) {
    log_.print(' ');
    if (mb_.txFrame()[i] < 16) log_.print('0');
    log_.print(mb_.txFrame()[i], HEX);
  }
  log_.print(F("  RX:"));
  for (uint16_t i = 0; i < mb_.rxLen(); i++) {
    log_.print(' ');
    if (mb_.rxFrame()[i] < 16) log_.print('0');
    log_.print(mb_.rxFrame()[i], HEX);
  }
  if (mb_.junkLen()) {
    log_.print(F("  JUNK:"));
    for (uint8_t i = 0; i < mb_.junkLen(); i++) {
      log_.print(' ');
      if (mb_.junkFrame()[i] < 16) log_.print('0');
      log_.print(mb_.junkFrame()[i], HEX);
    }
  }
  log_.print(F("  -> "));
  log_.print(ModbusMaster::resultName(rc));
  log_.print(F(" "));
  log_.print(mb_.lastResponseMs());
  log_.println(F(" ms"));
}

void BoilerTester::decodeInput(const uint16_t *r, uint8_t n) {
  data_.devId     = r[0];
  data_.fw        = r[1];
  data_.tempX10   = (int16_t)r[2];
  data_.status    = r[3];
  data_.pt100Raw  = (n > 4) ? r[4] : 0;
  data_.currentmA = (n > 5) ? r[5] : 0;
  data_.valid     = true;
  data_.lastOkMs  = millis();
  data_.respMs    = mb_.lastResponseMs();
}

void BoilerTester::checkTransfer() {
  if (!xferCheck_ || millis() - xferMs_ < XFER_CHECK_MS) return;
  xferCheck_ = false;
  uint16_t s = data_.status;
  bool srcOk  = ((s & BST_SRC_SOLAR) != 0) == xferWant_;
  bool fbOk   = xferWant_ ? ((s & BST_FB_SOLAR) && !(s & BST_FB_GRID))
                          : ((s & BST_FB_GRID)  && !(s & BST_FB_SOLAR));
  bool noMism = !(s & BST_MISMATCH);
  log_.print(F("transfer check ("));
  log_.print(xferWant_ ? F("SOLAR") : F("GRID"));
  log_.print(F("): src="));   log_.print(srcOk  ? F("ok") : F("BAD"));
  log_.print(F(" feedback=")); log_.print(fbOk  ? F("ok") : F("BAD"));
  log_.print(F(" mismatch=")); log_.print(noMism ? F("no") : F("YES"));
  log_.println((srcOk && fbOk && noMism) ? F("  -> PASS") : F("  -> FAIL"));
}

void BoilerTester::handleDone() {
  int rc = mb_.result();
  switch (job_) {
    case J_POLL_INPUT:
      countResult(rc);
      dumpFrames(rc);
      if (rc == ModbusMaster::OK) {
        decodeInput(mb_.regs(), mb_.regCount());
        coilsDue_ = true;                    // read the coils next
        checkTransfer();
      } else {
        data_.ok = false;
        if (rc == ModbusMaster::ERR_EXCEPTION && mb_.lastException() == 2 && data_.regCount == 6) {
          data_.regCount = 4;                // older BoilerNode FW: regs 0..3 only
          log_.println(F("slave has no reg 4/5 (old FW) -> reading 4 regs"));
        }
      }
      break;

    case J_POLL_COILS:
      countResult(rc);
      dumpFrames(rc);
      data_.ok = (rc == ModbusMaster::OK);
      if (rc == ModbusMaster::OK && mb_.regCount() >= 2) {
        data_.coilSource = mb_.regs()[0];
        data_.coilHeat   = mb_.regs()[1];
        data_.coilsValid = true;
      }
      break;

    case J_WRITE_COIL:
      countResult(rc);
      dumpFrames(rc);
      log_.print(F("write coil "));
      log_.print(wrCoil_);
      log_.print(F(" = "));
      log_.print(wrValue_ ? 1 : 0);
      log_.print(F(": "));
      log_.print(ModbusMaster::resultName(rc));
      if (rc == ModbusMaster::ERR_EXCEPTION) { log_.print(F(" 0x")); log_.print(mb_.lastException(), HEX); }
      log_.println();
      if (rc == ModbusMaster::OK && wrCoil_ == 0) {
        xferCheck_ = true; xferWant_ = wrValue_; xferMs_ = millis();
        log_.println(F("  (transfer switch feedback is checked in ~3.5 s)"));
      }
      lastCycleMs_ = 0;                      // poll right away to show the change
      break;

    case J_MANUAL: {
      countResult(rc);
      bool v = verbose_; verbose_ = true; dumpFrames(rc); verbose_ = v;
      if (rc == ModbusMaster::ERR_EXCEPTION) {
        log_.print(F("  exception 0x")); log_.println(mb_.lastException(), HEX);
      }
      for (uint16_t i = 0; i < mb_.regCount(); i++) {
        log_.print(F("  [")); log_.print(manAddr_ + i); log_.print(F("] = "));
        log_.print(mb_.regs()[i]);
        log_.print(F(" (0x")); log_.print(mb_.regs()[i], HEX); log_.println(F(")"));
      }
      break;
    }

    case J_TEST:   finishTestStep(rc);   break;
    case J_DETECT: finishDetectStep(rc); break;
    case J_NONE:   break;
  }
}

// ---------------------------------------------------------------------------
// Self-test
// ---------------------------------------------------------------------------

bool BoilerTester::startTestStep() {
  const TestStep &s = TEST_STEPS[testStep_];
  uint8_t  id   = slave_ + s.slaveOfs;
  uint16_t addr = (s.flags & SF_ADDR_END) ? data_.regCount : s.addr;
  uint16_t cv   = (s.flags & SF_LEN_REGS) ? data_.regCount : s.cv;

  if (s.flags & (SF_COIL0_VAL | SF_COIL1_VAL)) {
    if (!data_.coilsValid) {                 // cannot rewrite an unknown value
      log_.print(F("  SKIP ")); log_.print(s.name); log_.println(F(" (coil state unknown) -> FAIL"));
      testFails_++;
      testStep_++;
      if (testStep_ >= TEST_STEP_COUNT) finishTestStep(ModbusMaster::OK); // ends the test
      return false;
    }
    cv = (s.flags & SF_COIL0_VAL) ? data_.coilSource : data_.coilHeat;
  }

  switch (s.fc) {
    case 1: return mb_.beginReadCoils(id, addr, cv);
    case 3: return mb_.beginReadHolding(id, addr, cv);
    case 4: return mb_.beginReadInput(id, addr, cv);
    case 5: return mb_.beginWriteCoil(id, addr, cv != 0);
    case 6: return mb_.beginWriteSingle(id, addr, cv);
  }
  return false;
}

void BoilerTester::finishTestStep(int rc) {
  if (testStep_ < 0) return;
  if (testStep_ >= TEST_STEP_COUNT) {        // reached the end via a SKIP
    goto done;
  }
  {
    const TestStep &s = TEST_STEPS[testStep_];
    bool pass = (rc == s.expect);
    if (pass && s.expect == ModbusMaster::ERR_EXCEPTION) pass = (mb_.lastException() == s.exc);

    if (rc == ModbusMaster::OK && (s.flags & SF_CHECK_ID)) {
      decodeInput(mb_.regs(), mb_.regCount());
      if ((data_.devId & 0xFF) != slave_) pass = false;
    }
    if (rc == ModbusMaster::OK && (s.flags & SF_STORE_COILS) && mb_.regCount() >= 2) {
      data_.coilSource = mb_.regs()[0];
      data_.coilHeat   = mb_.regs()[1];
      data_.coilsValid = true;
    }

    if (s.repeat > 1) {                      // burst: count errors, report once
      if (!pass) testRepeatErr_++;
      if (++testRepeat_ < s.repeat) return;  // same step again
      pass = (testRepeatErr_ == 0);
    }

    log_.print(pass ? F("  PASS ") : F("  FAIL "));
    log_.print(s.name);
    if (s.repeat > 1) {
      log_.print(F("  errors ")); log_.print(testRepeatErr_);
      log_.print('/'); log_.print(s.repeat);
    } else {
      log_.print(F("  -> ")); log_.print(ModbusMaster::resultName(rc));
      if (rc == ModbusMaster::ERR_EXCEPTION) { log_.print(F(" 0x")); log_.print(mb_.lastException(), HEX); }
      if (rc == ModbusMaster::OK) { log_.print(F(" ")); log_.print(mb_.lastResponseMs()); log_.print(F(" ms")); }
    }
    if ((s.flags & SF_CHECK_ID) && rc == ModbusMaster::OK) {
      log_.print(F("  id=0x")); log_.print(data_.devId, HEX);
      log_.print(F(" bank=")); log_.print(data_.devId >> 8);
      log_.print(F(" fw=")); log_.print(data_.fw);
    }
    log_.println();
    if (!pass) testFails_++;

    testRepeat_ = 0; testRepeatErr_ = 0;
    testStep_++;
    if (testStep_ < TEST_STEP_COUNT) return;
  }
done:
  lastTestFails_ = testFails_;
  lastTestSteps_ = TEST_STEP_COUNT;
  log_.print(F("--- SELF-TEST "));
  log_.print(testFails_ == 0 ? F("PASSED") : F("FAILED"));
  log_.print(F(" (")); log_.print(TEST_STEP_COUNT - testFails_);
  log_.print('/'); log_.print(TEST_STEP_COUNT); log_.println(F(" ok) ---"));
  testStep_ = -1;
  lastCycleMs_ = 0;
}

// ---------------------------------------------------------------------------
// Parity auto-detect: try 8N1 / 8E1 / 8O1, read input reg 0, expect 0x..0C.
// ---------------------------------------------------------------------------

bool BoilerTester::startDetectStep() {
  mb_.setConfig(mb_.baud(), DETECT_MODES[detectStep_]);
  return mb_.beginReadInput(slave_, 0, 1);
}

void BoilerTester::finishDetectStep(int rc) {
  bool hit = (rc == ModbusMaster::OK && mb_.regCount() >= 1 && (mb_.regs()[0] & 0xFF) == slave_);
  log_.print(F("  8")); log_.print(DETECT_NAMES[detectStep_]); log_.print(F("1: "));
  log_.println(hit ? "ANSWER" : ModbusMaster::resultName(rc));
  if (hit) {
    detectFound_ = true;
    log_.print(F("--- parity found: 8")); log_.print(DETECT_NAMES[detectStep_]); log_.println(F("1 ---"));
    detectStep_ = -1;
    lastCycleMs_ = 0;
    return;
  }
  if (++detectStep_ < DETECT_COUNT) return;
  mb_.setConfig(mb_.baud(), detectSaved_);   // nothing answered: restore
  log_.println(F("--- no answer with any parity (setting restored) ---"));
  detectStep_ = -1;
  lastCycleMs_ = 0;
}

// ---------------------------------------------------------------------------

void BoilerTester::printData(Print &out) const {
  const BoilerData &d = data_;
  out.print(F("BoilerNode 0x")); out.print(slave_, HEX);
  out.print(F("  ")); out.print(mb_.baud()); out.print(F(" 8")); out.print(mb_.parityChar()); out.println('1');
  if (!d.valid) { out.println(F("  no data yet")); return; }
  out.print(F("  last read: ")); out.print(d.ok ? F("OK") : F("ERROR"));
  out.print(F(", ")); out.print((millis() - d.lastOkMs) / 1000); out.print(F(" s ago, resp "));
  out.print(d.respMs); out.println(F(" ms"));
  out.print(F("  reg0 ID     0x")); out.print(d.devId, HEX);
  out.print(F("  (bank ")); out.print(d.devId >> 8); out.println(F(")"));
  out.print(F("  reg1 FW     ")); out.println(d.fw);
  out.print(F("  reg2 temp   ")); out.print(d.tempX10 / 10.0f, 1); out.println(F(" C"));
  out.print(F("  reg3 status 0x")); out.println(d.status, HEX);
  out.print(F("     sensor ")); out.print((d.status & BST_SENSOR_OK) ? F("OK") : F("BAD"));
  out.print(F(", source ")); out.print((d.status & BST_SRC_SOLAR) ? F("SOLAR") : F("GRID"));
  out.print(F(", power relay ")); out.println((d.status & BST_POWER_ON) ? F("ON") : F("off"));
  out.print(F("     stuck ")); out.print((d.status & BST_STUCK) ? F("YES") : F("no"));
  out.print(F(", feedback GRID=")); out.print((d.status & BST_FB_GRID) ? 1 : 0);
  out.print(F(" SOLAR=")); out.print((d.status & BST_FB_SOLAR) ? 1 : 0);
  out.print(F(", mismatch ")); out.println((d.status & BST_MISMATCH) ? F("YES") : F("no"));
  if (d.regCount > 4) {
    out.print(F("  reg4 PT100  ")); out.println(d.pt100Raw);
    out.print(F("  reg5 I      ")); out.print(d.currentmA); out.println(F(" mA"));
  }
  if (d.coilsValid) {
    out.print(F("  coil0 source ")); out.print(d.coilSource ? F("SOLAR") : F("GRID"));
    out.print(F(", coil1 heat enable ")); out.println(d.coilHeat ? 1 : 0);
  }
  const CommStats &s = stats_;
  out.print(F("  comm: ok ")); out.print(s.ok);
  out.print(F(" timeout ")); out.print(s.timeout);
  out.print(F(" crc ")); out.print(s.crc);
  out.print(F(" exc ")); out.print(s.exc);
  out.print(F(" other ")); out.print(s.other);
  out.print(F("  noise bytes ")); out.println(mb_.junkBytes());
}
