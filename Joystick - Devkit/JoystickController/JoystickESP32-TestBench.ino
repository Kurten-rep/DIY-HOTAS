#include <Wire.h>
#include <WiFi.h>
#include "esp_wifi.h"

/* ================================
 *          Pin Mapping
 * ================================ */
const int PIN_PL = 13;
const int PIN_CP = 18;
const int PIN_Q7 = 19;

const int WIRE0_SDA = 21, WIRE0_SCL = 22;
const int WIRE1_SDA = 32, WIRE1_SCL = 33;
const uint8_t AS5600_ADDR = 0x36;

/* ================================
 *     Filtering & Timing State
 * ================================ */
uint16_t lastX = 2048, lastY = 2048;
const uint16_t MAX_JUMP = 600; // Anti-spike threshold

// Telemetry & Diagnostic state
uint16_t rawX = 0, rawY = 0;
uint16_t filteredX = 2048, filteredY = 2048;
bool statusX = false, statusY = false;
uint32_t rawButtons = 0;

unsigned long lastPrintTime = 0;
const unsigned long PRINT_INTERVAL_MS = 100; // 10 Hz USB Serial refresh

/* ===========================================================
 * CRC-8 Checksum (Polynomial 0x31)
 * =========================================================== */
uint8_t getCRC8(uint8_t *data, byte len) {
  uint8_t crc = 0x00;
  for (byte b = 0; b < len; b++) {
    crc ^= data[b];
    for (byte i = 8; i > 0; i--) {
      if (crc & 0x80) crc = (crc << 1) ^ 0x31;
      else crc <<= 1;
    }
  }
  return crc;
}

/* ===========================================================
 * Hardware Filter Setup (AS5600 Internal Registers)
 * =========================================================== */
void configureAS5600Registers(TwoWire &bus, const char* busName) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(0x07); // CONF register MSB
  
  // High byte: Power Normal (00), Hysteresis 3 LSB (11), Output Digital (00)
  bus.write(0x00); 
  // Low byte: PWM 115Hz (00), Slow Filter 16x (00), Fast Filter Thresh 6 LSB (001)
  bus.write(0x3C); 
  
  uint8_t err = bus.endTransmission();
  if (err == 0) {
    Serial.printf("  [%s] AS5600 Hardware Filter Configured (16x SF, 3 LSB Hysteresis)\n", busName);
  } else {
    Serial.printf("  [%s ERROR] Failed to write CONF register (Code %d)\n", busName, err);
  }
}

/* ===========================================================
 * readValidatedAngle (Anti-Spike, Circular Wrap, Anti-Jitter)
 * =========================================================== */
uint16_t readValidatedAngle(TwoWire &bus, uint16_t &lastVal, uint16_t &rawOut) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(0x0E); // ANGLE register MSB
  if (bus.endTransmission() != 0) return lastVal;

  bus.requestFrom(AS5600_ADDR, (uint8_t)2);
  if (bus.available() >= 2) {
    uint16_t raw = (bus.read() << 8) | bus.read();
    rawOut = raw; // Save un-filtered raw value for telemetry inspection

    // 1. Calculate shortest distance across 12-bit circular space (0..4095)
    int16_t diff = (int16_t)raw - (int16_t)lastVal;
    if (diff > 2048)  diff -= 4096;
    if (diff < -2048) diff += 4096;

    // 2. Anti-Spike Filter: Discard massive glitch jumps
    if (abs(diff) > MAX_JUMP) return lastVal;

    // 3. Anti-Jitter Deadband: Lock output when resting
    if (abs(diff) <= 2) return lastVal;

    // 4. Exponential Moving Average (EMA) Smoothing
    float alpha = 0.25f;
    int16_t smoothedDiff = (int16_t)(diff * alpha);

    int32_t newPos = (int32_t)lastVal + smoothedDiff;
    if (newPos >= 4096) newPos -= 4096;
    if (newPos < 0)     newPos += 4096;

    lastVal = (uint16_t)newPos;
    return lastVal;
  }

  return lastVal;
}

/* ===========================================================
 * Optimized 74HC165 Button Reader
 * =========================================================== */
uint32_t readButtons() {
  uint32_t data = 0;

  digitalWrite(PIN_PL, LOW);
  digitalWrite(PIN_PL, HIGH);

  for (int i = 0; i < 32; i++) {
    if (digitalRead(PIN_Q7)) data |= (1UL << (31 - i));
    digitalWrite(PIN_CP, HIGH);
    digitalWrite(PIN_CP, LOW);
  }
  return data;
}

void printBinary32(uint32_t val) {
  for (int i = 31; i >= 0; i--) {
    Serial.print((val >> i) & 1 ? '1' : '0');
    if (i % 8 == 0 && i != 0) Serial.print(' ');
  }
}

/* ===========================================================
 * Setup
 * =========================================================== */
void setup() {
  // Disable wireless radios
  btStop();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  esp_wifi_stop();

  // USB Serial Monitor Diagnostics
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=============================================");
  Serial.println("  HOTAS ESP32 Anti-Jitter Diagnostic Bench   ");
  Serial.println("=============================================\n");

  // Telemetry Link UART2 (Swapped Pins: TX=16, RX=17)
  Serial2.begin(250000, SERIAL_8N1, 16, 17);

  // Shift-Register Pin Setup
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);
  digitalWrite(PIN_CP, LOW);
  digitalWrite(PIN_PL, HIGH);

  // Initialize Wire (X-Axis)
  Wire.begin(WIRE0_SDA, WIRE0_SCL);
  Wire.setClock(400000);
  configureAS5600Registers(Wire, "Wire (X-Axis)");

  // Initialize Wire1 (Y-Axis)
  Wire1.begin(WIRE1_SDA, WIRE1_SCL);
  Wire1.setClock(400000);
  configureAS5600Registers(Wire1, "Wire1 (Y-Axis)");

  Serial.println("\nStarting telemetry stream & diagnostic output...\n");
}

/* ===========================================================
 * Main Diagnostic Loop
 * =========================================================== */
void loop() {
  // 1. High-speed sampling
  filteredX = readValidatedAngle(Wire,  lastX, rawX);
  filteredY = readValidatedAngle(Wire1, lastY, rawY);
  rawButtons = readButtons();

  // 2. Stream 10-byte binary packet over UART2 (TX=16)
  uint8_t packet[10];
  packet[0] = 0xAA;
  packet[1] = (uint8_t)(filteredX >> 8);
  packet[2] = (uint8_t)(filteredX & 0xFF);
  packet[3] = (uint8_t)(filteredY >> 8);
  packet[4] = (uint8_t)(filteredY & 0xFF);
  packet[5] = (uint8_t)(rawButtons >> 24);
  packet[6] = (uint8_t)(rawButtons >> 16);
  packet[7] = (uint8_t)(rawButtons >> 8);
  packet[8] = (uint8_t)(rawButtons & 0xFF);
  packet[9] = getCRC8(&packet[1], 8);
  Serial2.write(packet, 10);

  // 3. Human-Readable USB Serial Monitoring (10 Hz)
  if (millis() - lastPrintTime >= PRINT_INTERVAL_MS) {
    lastPrintTime = millis();

    Serial.printf("X [Raw: %4d | Filt: %4d] | Y [Raw: %4d | Filt: %4d] | BTN: [",
      rawX, filteredX,
      rawY, filteredY
    );
    printBinary32(rawButtons);
    Serial.println("]");
  }

  delay(1); 
}
