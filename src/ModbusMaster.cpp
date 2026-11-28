#include "ModbusMaster.h"

ModbusMaster::ModbusMaster(USARTClass &serial, const DigitalPin &dePin)
  : serial_(serial), de_(dePin), baud_(9600), config_(SERIAL_8N1),
    timeoutMs_(300), gapMs_(4), lastException_(0),
    state_(IDLE), result_(OK),
    reqSlave_(0), reqFc_(0), reqCount_(0), txLen_(0), txStartMicros_(0), txDoneMicros_(0),
    rxLen_(0), rxStart_(0), rxLast_(0), respMs_(0), regCount_(0), junkBytes_(0), junkLen_(0) {}

void ModbusMaster::begin(uint32_t baud, UARTClass::UARTModes config) {
  de_.beginOutput();
  de_.write(false);          // start in receive mode
  // First-time init: do NOT call end() here. On the Due, end() runs flush(),
  // which waits for TXEMPTY - on a port that was never begin()'d (no clock)
  // that bit never sets, so it would hang forever.
  baud_   = baud;
  config_ = config;
  serial_.begin(baud_, config_);
  recomputeGap();
  state_ = IDLE;
}

void ModbusMaster::setConfig(uint32_t baud, UARTClass::UARTModes config) {
  // Reconfigure a running port. end() is safe here: begin() already ran.
  baud_   = baud;
  config_ = config;
  serial_.end();
  serial_.begin(baud_, config_);
  recomputeGap();
  state_ = IDLE;
}

char ModbusMaster::parityChar() const {
  if (config_ == SERIAL_8E1) return 'E';
  if (config_ == SERIAL_8O1) return 'O';
  return 'N';
}

void ModbusMaster::recomputeGap() {
  // End-of-frame gap ~ 3.5 char times, minimum 2 ms.
  uint32_t g = 40000UL / baud_;
  if (g < 2) g = 2;
  gapMs_ = (uint16_t)g;
}

const char *ModbusMaster::resultName(int rc) {
  switch (rc) {
    case OK:            return "OK";
    case ERR_TIMEOUT:   return "TIMEOUT";
    case ERR_CRC:       return "CRC";
    case ERR_SLAVE:     return "SLAVE";
    case ERR_EXCEPTION: return "EXC";
    case ERR_REPLY:     return "REPLY";
  }
  return "?";
}

// Standard MODBUS CRC-16 (poly 0xA001, init 0xFFFF). Low byte goes first.
uint16_t ModbusMaster::crc16(const uint8_t *buf, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else         crc >>= 1;
    }
  }
  return crc;
}

bool ModbusMaster::beginReadCoils(uint8_t slave, uint16_t addr, uint16_t count) {
  if (count < 1 || count > 125) return false;      // limited by regs_[] size
  return startRequest(0x01, slave, addr, count);
}

bool ModbusMaster::beginReadHolding(uint8_t slave, uint16_t addr, uint16_t count) {
  if (count < 1 || count > 125) return false;
  return startRequest(0x03, slave, addr, count);
}

bool ModbusMaster::beginReadInput(uint8_t slave, uint16_t addr, uint16_t count) {
  if (count < 1 || count > 125) return false;
  return startRequest(0x04, slave, addr, count);
}

bool ModbusMaster::beginWriteCoil(uint8_t slave, uint16_t addr, bool on) {
  return startRequest(0x05, slave, addr, on ? 0xFF00 : 0x0000);
}

bool ModbusMaster::beginWriteSingle(uint8_t slave, uint16_t addr, uint16_t value) {
  return startRequest(0x06, slave, addr, value);
}

bool ModbusMaster::startRequest(uint8_t fc, uint8_t slave, uint16_t addr, uint16_t cv) {
  if (isBusy()) return false;

  reqFc_    = fc;
  reqSlave_ = slave;
  reqCount_ = (fc == 0x05 || fc == 0x06) ? 1 : cv;   // writes have no count

  txBuf_[0] = slave;
  txBuf_[1] = fc;
  txBuf_[2] = addr >> 8;  txBuf_[3] = addr & 0xFF;
  txBuf_[4] = cv >> 8;    txBuf_[5] = cv & 0xFF;
  uint16_t crc = crc16(txBuf_, 6);
  txBuf_[6] = crc & 0xFF; txBuf_[7] = crc >> 8;
  txLen_ = 8;

  rxLen_ = 0;
  junkLen_ = 0;
  regCount_ = 0;
  lastException_ = 0;
  beginTx();
  return true;
}

void ModbusMaster::beginTx() {
  while (serial_.available()) serial_.read();   // drop stale bytes

  // Switch the driver on, but send the first byte only one char time later.
  // On a bus without bias resistors the line may float low before DE goes
  // high; the jump to idle can look like a start bit to the slave and would
  // spoil our address byte if it came right away.
  de_.write(true);
  uint32_t charUs = 11UL * 1000000UL / baud_;
  txStartMicros_ = micros() + charUs;
  state_ = PRE_TX;
}

void ModbusMaster::sendFrame() {
  serial_.write(txBuf_, txLen_);   // non-blocking (goes into the TX buffer)

  // When will the last byte have left the USART? 11 bits/char (with parity)
  // plus a 2-char guard, so DE is never dropped too early.
  uint32_t charUs = 11UL * 1000000UL / baud_;
  txDoneMicros_ = micros() + (uint32_t)txLen_ * charUs + 2 * charUs;

  state_ = SENDING;
}

void ModbusMaster::tick() {
  if (state_ == SENDING && (int32_t)(micros() - txDoneMicros_) >= 0) {
    de_.write(false);              // receive mode, even if loop() is busy
  }
}

void ModbusMaster::poll() {
  switch (state_) {
    case IDLE:
    case COMPLETE:
      return;

    case PRE_TX:
      if ((int32_t)(micros() - txStartMicros_) >= 0) sendFrame();
      return;

    case SENDING:
      if ((int32_t)(micros() - txDoneMicros_) >= 0) {
        de_.write(false);           // receive mode before the slave answers
        rxLen_   = 0;
        rxStart_ = millis();
        rxLast_  = rxStart_;
        state_   = RECEIVING;
      }
      return;

    case RECEIVING:
      while (serial_.available()) {
        uint8_t b = serial_.read();
        // A frame must start with the slave address. Bytes before it are
        // line noise (e.g. a 0x00 glitch when the transceiver switches to
        // receive on a bus without bias resistors): drop and count them.
        if (rxLen_ == 0 && b != reqSlave_) {
          junkBytes_++;
          if (junkLen_ < sizeof(junkBuf_)) junkBuf_[junkLen_++] = b;
          continue;
        }
        if (rxLen_ < sizeof(rxBuf_)) rxBuf_[rxLen_++] = b;
        rxLast_ = millis();
      }
      if (rxLen_ == 0) {
        if (millis() - rxStart_ > timeoutMs_) finish(ERR_TIMEOUT);
      } else {
        if (millis() - rxLast_ > gapMs_) parseResponse();
      }
      return;
  }
}

void ModbusMaster::finish(int rc) {
  respMs_ = rxLast_ - rxStart_;
  result_ = rc;
  state_  = COMPLETE;
}

void ModbusMaster::parseResponse() {
  uint16_t got = rxLen_;

  if (got < 5) { finish(ERR_REPLY); return; }

  uint16_t rcrc = crc16(rxBuf_, got - 2);
  uint16_t wire = rxBuf_[got - 2] | (rxBuf_[got - 1] << 8);
  if (rcrc != wire) { finish(ERR_CRC); return; }

  if (rxBuf_[0] != reqSlave_) { finish(ERR_SLAVE); return; }
  if (rxBuf_[1] == (uint8_t)(reqFc_ | 0x80)) { lastException_ = rxBuf_[2]; finish(ERR_EXCEPTION); return; }
  if (rxBuf_[1] != reqFc_) { finish(ERR_REPLY); return; }

  if (reqFc_ == 0x05 || reqFc_ == 0x06) {
    // A write is answered with an exact echo of the request.
    if (got != 8 || memcmp(rxBuf_, txBuf_, 6) != 0) { finish(ERR_REPLY); return; }
    finish(OK);
    return;
  }

  uint8_t byteCount = rxBuf_[2];
  if (reqFc_ == 0x01) {
    if (byteCount != (reqCount_ + 7) / 8 || got != 5U + byteCount) { finish(ERR_REPLY); return; }
    for (uint16_t i = 0; i < reqCount_; i++) {
      regs_[i] = (rxBuf_[3 + (i >> 3)] >> (i & 7)) & 1;
    }
  } else {
    if (byteCount != reqCount_ * 2 || got != 5U + byteCount) { finish(ERR_REPLY); return; }
    for (uint16_t i = 0; i < reqCount_; i++) {
      regs_[i] = (rxBuf_[3 + i * 2] << 8) | rxBuf_[3 + i * 2 + 1];
    }
  }
  regCount_ = reqCount_;
  finish(OK);
}
