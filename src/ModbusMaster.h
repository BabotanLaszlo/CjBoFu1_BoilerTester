/*
 * ModbusMaster - a fully non-blocking MODBUS RTU master on an RS485 USART.
 *
 * Hardware (CjBoFu1):
 *   - UART1 (TxD1 = D18, RxD1 = D19) -> U5 (75LBC176 RS485 transceiver).
 *     On the Arduino Due this port is "Serial1" (type USARTClass).
 *   - Direction (DE and /RE tied) = net RS485_DEnRE = PA15 = Arduino D24.
 *     HIGH = transmit, LOW = receive.
 *
 * NOTE: Serial1 is a USARTClass. Keep the USARTClass& type: calling begin()
 * through a UARTClass& would run the plain UART init (begin() is not virtual)
 * and set the wrong character length on the USART.
 *
 * Non-blocking use:
 *   1. Start a request with one of the begin...() functions. It returns false
 *      if a transaction is still running.
 *   2. Call poll() often from loop(). It never blocks (the transmit end is
 *      timed, the receive end is an inter-byte gap).
 *   3. When isDone() is true, read result(), and for a read regs()/regCount().
 *   4. Call reset() to release the result and allow the next request.
 *
 * Supported function codes:
 *   0x01 read coils, 0x03 read holding, 0x04 read input,
 *   0x05 write single coil, 0x06 write single register.
 */
#pragma once

#include <Arduino.h>
#include "DigitalPin.h"

class ModbusMaster {
public:
  // Return codes. OK is 0; errors are negative.
  enum Result {
    OK            =  0,
    ERR_TIMEOUT   = -1,   // no (complete) response in time
    ERR_CRC       = -2,   // CRC mismatch
    ERR_SLAVE     = -3,   // reply came from a different slave address
    ERR_EXCEPTION = -4,   // slave returned a MODBUS exception
    ERR_REPLY     = -5,   // malformed / unexpected reply
  };

  enum State { IDLE, PRE_TX, SENDING, RECEIVING, COMPLETE };

  ModbusMaster(USARTClass &serial, const DigitalPin &dePin);

  void begin(uint32_t baud, UARTClass::UARTModes config = SERIAL_8N1);
  void setConfig(uint32_t baud, UARTClass::UARTModes config);
  void setTimeout(uint16_t ms) { timeoutMs_ = ms; }

  uint32_t baud()             const { return baud_; }
  UARTClass::UARTModes config() const { return config_; }
  char     parityChar()       const;     // 'N', 'E' or 'O'
  uint16_t timeout()          const { return timeoutMs_; }
  uint8_t  lastException()    const { return lastException_; }

  // Start a request. Returns false if busy or the arguments are invalid.
  bool beginReadCoils  (uint8_t slave, uint16_t addr, uint16_t count); // FC01
  bool beginReadHolding(uint8_t slave, uint16_t addr, uint16_t count); // FC03
  bool beginReadInput  (uint8_t slave, uint16_t addr, uint16_t count); // FC04
  bool beginWriteCoil  (uint8_t slave, uint16_t addr, bool on);        // FC05
  bool beginWriteSingle(uint8_t slave, uint16_t addr, uint16_t value); // FC06

  // Step the state machine; call often from loop(). Never blocks.
  void poll();

  // Call from a 1 ms timer interrupt (sysTickHook). It only drops DE when the
  // frame is out, so a busy loop() (e.g. an LCD redraw) can not keep the
  // driver on and talk over the slave's answer. The answer bytes wait in the
  // Serial RX buffer until poll() reads them.
  void tick();

  bool isIdle() const { return state_ == IDLE; }
  bool isBusy() const { return state_ == PRE_TX || state_ == SENDING || state_ == RECEIVING; }
  bool isDone() const { return state_ == COMPLETE; }
  int  result() const { return result_; }

  // Valid after isDone() for a read. For FC01 each value is 0 or 1.
  uint16_t        regCount() const { return regCount_; }
  const uint16_t *regs()     const { return regs_; }

  // Raw frames of the last transaction (for a hex dump).
  const uint8_t *txFrame() const { return txBuf_; }
  uint8_t        txLen()   const { return txLen_; }
  const uint8_t *rxFrame() const { return rxBuf_; }
  uint16_t       rxLen()   const { return rxLen_; }
  uint32_t       lastResponseMs() const { return respMs_; }  // TX end -> frame end
  uint32_t       junkBytes() const { return junkBytes_; }      // dropped noise bytes
  void           clearJunk()       { junkBytes_ = 0; }
  // Noise bytes dropped in the last transaction (first 16 kept, for a dump).
  const uint8_t *junkFrame() const { return junkBuf_; }
  uint8_t        junkLen()   const { return junkLen_; }

  // Release the result and go back to IDLE (ready for the next request).
  void reset() { if (state_ == COMPLETE) state_ = IDLE; }

  static const char *resultName(int rc);

private:
  static uint16_t crc16(const uint8_t *buf, uint16_t len);

  bool startRequest(uint8_t fc, uint8_t slave, uint16_t addr, uint16_t countOrValue);
  void beginTx();
  void sendFrame();
  void finish(int rc);
  void parseResponse();
  void recomputeGap();

  USARTClass          &serial_;
  DigitalPin           de_;
  uint32_t             baud_;
  UARTClass::UARTModes config_;
  uint16_t             timeoutMs_;
  uint16_t             gapMs_;         // inter-byte gap = end of frame
  uint8_t              lastException_;

  volatile State state_;
  int      result_;

  // Current request.
  uint8_t  reqSlave_;
  uint8_t  reqFc_;
  uint16_t reqCount_;
  uint8_t  txBuf_[8];
  uint8_t  txLen_;
  uint32_t txStartMicros_;            // DE is on, the first byte goes out at this time
  uint32_t txDoneMicros_;             // when the last byte has left the USART

  // Response buffer + timers.
  uint8_t  rxBuf_[260];
  uint16_t rxLen_;
  uint32_t rxStart_;
  uint32_t rxLast_;
  uint32_t respMs_;
  uint32_t junkBytes_;
  uint8_t  junkBuf_[16];
  uint8_t  junkLen_;

  // Decoded registers / coils.
  uint16_t regs_[125];
  uint16_t regCount_;
};
