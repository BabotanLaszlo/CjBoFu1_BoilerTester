/*
 * CjBoFu1 MODBUS tester  -  first target: BoilerNode
 * ==================================================
 * Board : Voltie CjBoFu1   (MCU: AT91SAM3X8E, same chip as Arduino Due)
 * Env   : PlatformIO, platform=atmelsam, board=dueUSB, framework=arduino
 *
 * The tester is a MODBUS RTU master. It polls the BoilerNode (the boiler
 * controller made from a VoltieMeter, slave 0x0C, 9600 baud), shows the data
 * on the LCD, lets you switch its two coils with the buttons, and runs a
 * non-blocking self-test. Debug console + commands on the Native USB port.
 *
 *   Serial1   = USART0 (TxD1 = D18, RxD1 = D19) -> U5 75LBC176 RS485.
 *   SerialUSB = Native USB port -> console ('h' = help).
 *
 * -------------------------------------------------------------------------
 * Pin map (from CjBofu1.pdf; same as CjBoFu2 except the RS485 port):
 *   RS485 U5  D = TxD1 (D18), R = RxD1 (D19), DE+/RE = RS485_DEnRE = PA15 = D24
 *             bus on J7 (1 = GND, 2 = B, 3 = A), JMP2 = 100R termination
 *   Buttons   S1=32 S2=31 S3=29 S4=11 S5=12 S6=30 S7=PA5 S8=27 (to GND)
 *   LCD U8    ST7735, CS=10 DC/RS=44 RST=3, hardware SPI0
 *   RGB D3    RED=PC11 (PIO) GREEN=D72 (PC30) BLUE=D73 (PA21), common cathode
 * -------------------------------------------------------------------------
 *
 * Buttons:
 *   S1 = source GRID <-> SOLAR (coil 0)   S2 = heat enable on/off (coil 1)
 *   S3 = cyclic poll on/off               S4 = self-test
 *   S5 = parity auto-detect               S8 = clear the comm counters
 * RGB LED: GREEN = last poll OK, RED = comm error, YELLOW = poll stopped,
 *          BLUE = self-test / detect running.
 */

#include <Arduino.h>
#include "Button.h"
#include "RgbLed.h"
#include "TesterDisplay.h"
#include "ModbusMaster.h"
#include "BoilerTester.h"
#include "Console.h"

// ---- Buttons S1..S8 (S9 is the hardware reset) ----
Button buttons[8] = {
  Button(DigitalPin(32),            "S1"),
  Button(DigitalPin(31),            "S2"),
  Button(DigitalPin(29),            "S3"),
  Button(DigitalPin(11),            "S4"),
  Button(DigitalPin(12),            "S5"),
  Button(DigitalPin(30),            "S6"),
  Button(DigitalPin(PIOA, PIO_PA5), "S7"),   // PA5: no Arduino pin number
  Button(DigitalPin(27),            "S8"),
};
const uint8_t BUTTON_COUNT = 8;

// ---- RGB LED D3 (same wiring as CjBoFu2, colors verified there):
//      RED = PC11 (raw PIO), GREEN = D72 (PC30), BLUE = D73 (PA21) ----
RgbLed rgb(DigitalPin(PIOC, PIO_PC11), DigitalPin(72), DigitalPin(73));

// ---- LCD U8 (ST7735): CS=10, DC=44, RST=3 ----
TesterDisplay display(10, 44, 3);

// ---- MODBUS master on USART0 (Serial1), RS485 direction = PA15 = D24 ----
ModbusMaster modbus(Serial1, DigitalPin(24));

// Due core: called from SysTick every 1 ms. Return 0 = let the core count time.
extern "C" int sysTickHook(void) {
  modbus.tick();
  return 0;
}
BoilerTester boiler(modbus, SerialUSB);
Console      console(SerialUSB, modbus, boiler);

static uint32_t lastLcd = 0;
static uint32_t lastBtn = 0;

static void handleButtons() {
  const BoilerData &d = boiler.data();
  if (buttons[0].justPressed()) {                       // S1: source toggle
    bool solar = d.coilsValid ? !d.coilSource : true;
    boiler.writeSource(solar);
    SerialUSB.print(F("[S1] source -> ")); SerialUSB.println(solar ? F("SOLAR") : F("GRID"));
  }
  if (buttons[1].justPressed()) {                       // S2: heat enable toggle
    bool on = d.coilsValid ? !d.coilHeat : true;
    boiler.writeHeat(on);
    SerialUSB.print(F("[S2] heat enable -> ")); SerialUSB.println(on ? 1 : 0);
  }
  if (buttons[2].justPressed()) {                       // S3: poll on/off
    boiler.setPolling(!boiler.polling());
    SerialUSB.print(F("[S3] poll ")); SerialUSB.println(boiler.polling() ? F("on") : F("off"));
  }
  if (buttons[3].justPressed()) boiler.startSelfTest();     // S4
  if (buttons[4].justPressed()) boiler.startParityDetect(); // S5
  if (buttons[7].justPressed()) {                           // S8
    boiler.clearStats();
    SerialUSB.println(F("[S8] counters cleared"));
  }
}

static void updateLed() {
  if (boiler.testRunning() || boiler.detectRunning()) { rgb.set(false, false, true); return; }
  if (!boiler.polling())                              { rgb.set(true, true, false);  return; }
  const BoilerData &d = boiler.data();
  if (d.ok) rgb.set(false, true, false);
  else      rgb.set(true, false, false);
}

static void renderLcd() {
  const BoilerData &d = boiler.data();
  const CommStats  &s = boiler.stats();
  char t[40];

  snprintf(t, sizeof(t), "BOILER 0x%02X %lu 8%c1 %s", boiler.slave(),
           (unsigned long)modbus.baud(), modbus.parityChar(), boiler.polling() ? "" : "STOP");
  display.line(0, ST7735_CYAN, t);

  if (!d.valid) {
    display.line(1, ST7735_RED, "no data yet");
    for (uint8_t i = 2; i < 9; i++) display.line(i, ST7735_WHITE, "");
  } else {
    uint16_t age = (uint16_t)((millis() - d.lastOkMs) / 1000);
    snprintf(t, sizeof(t), "ID %04X bank%u FW %u", d.devId, d.devId >> 8, d.fw);
    display.line(1, ST7735_WHITE, t);

    int whole = d.tempX10 / 10, frac = abs(d.tempX10 % 10);
    snprintf(t, sizeof(t), "T %s%d.%d C  %s", (d.tempX10 < 0 && whole == 0) ? "-" : "",
             whole, frac, (d.status & BST_SENSOR_OK) ? "sensor OK" : "SENSOR BAD");
    display.line(2, (d.status & BST_SENSOR_OK) ? ST7735_GREEN : ST7735_RED, t);

    if (d.regCount > 4) snprintf(t, sizeof(t), "PT100 %u  I %u mA", d.pt100Raw, d.currentmA);
    else                snprintf(t, sizeof(t), "PT100/I: old FW (4 regs)");
    display.line(3, ST7735_WHITE, t);

    bool srcSolar = d.status & BST_SRC_SOLAR;
    snprintf(t, sizeof(t), "Src %s fb G%c S%c %s", srcSolar ? "SOLAR" : "GRID ",
             (d.status & BST_FB_GRID) ? '+' : '-', (d.status & BST_FB_SOLAR) ? '+' : '-',
             (d.status & BST_MISMATCH) ? "MISM" : "ok");
    display.line(4, (d.status & BST_MISMATCH) ? ST7735_RED : ST7735_YELLOW, t);

    snprintf(t, sizeof(t), "Relay %s  stuck %s", (d.status & BST_POWER_ON) ? "ON " : "off",
             (d.status & BST_STUCK) ? "YES" : "no");
    display.line(5, (d.status & BST_STUCK) ? ST7735_RED : ST7735_WHITE, t);

    if (d.coilsValid)
      snprintf(t, sizeof(t), "Coil src=%s heat=%u", d.coilSource ? "SOLAR" : "GRID", d.coilHeat ? 1 : 0);
    else
      snprintf(t, sizeof(t), "Coil: unknown");
    display.line(6, ST7735_MAGENTA, t);

    snprintf(t, sizeof(t), "Status 0x%02X  resp %lu ms", d.status, (unsigned long)d.respMs);
    display.line(7, ST7735_WHITE, t);

    snprintf(t, sizeof(t), "Last read %u s ago", age);
    display.line(8, age > 3 ? ST7735_RED : ST7735_WHITE, t);
  }

  snprintf(t, sizeof(t), "OK %lu  ERR %lu", (unsigned long)s.ok, (unsigned long)s.errors());
  display.line(9, s.errors() ? ST7735_ORANGE : ST7735_GREEN, t);
  snprintf(t, sizeof(t), "TO %lu CRC %lu EX %lu", (unsigned long)s.timeout,
           (unsigned long)s.crc, (unsigned long)s.exc);
  display.line(10, ST7735_WHITE, t);

  if (boiler.testRunning())           display.line(11, ST7735_BLUE, "self-test running...");
  else if (boiler.detectRunning())    display.line(11, ST7735_BLUE, "parity detect...");
  else if (boiler.lastTestFails() < 0) display.line(11, ST7735_WHITE, "S4=test S1=src S2=heat");
  else {
    snprintf(t, sizeof(t), "TEST %s %u/%u ok", boiler.lastTestFails() == 0 ? "PASS" : "FAIL",
             boiler.lastTestSteps() - boiler.lastTestFails(), boiler.lastTestSteps());
    display.line(11, boiler.lastTestFails() == 0 ? ST7735_GREEN : ST7735_RED, t);
  }
}

void setup() {
  SerialUSB.begin(115200);

  for (uint8_t i = 0; i < BUTTON_COUNT; i++) buttons[i].begin();
  rgb.begin();
  display.begin();

  modbus.begin(9600, SERIAL_8N1);   // BoilerNode default; 'a' or S5 detects parity
  modbus.setTimeout(300);

  console.begin();
}

void loop() {
  // Buttons sampled every 20 ms = simple debounce (a bounce must not
  // toggle a coil twice).
  if (millis() - lastBtn >= 20) {
    lastBtn = millis();
    for (uint8_t i = 0; i < BUTTON_COUNT; i++) buttons[i].update();
    handleButtons();
  }

  modbus.poll();       // non-blocking MODBUS state machine
  boiler.update();     // runs the next job when the bus is free
  console.update();    // USB commands

  if (millis() - lastLcd >= 250) {
    lastLcd = millis();
    renderLcd();
    updateLed();
  }

  delay(1);
}
