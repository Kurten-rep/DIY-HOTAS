#include <Wire.h>
#include <WiFi.h>
#include "esp_wifi.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ===========================================================
 * Hardware Definitions & Pin Mapping
 * =========================================================== */
#define PIN_PL    13  // Shift Register Latch (/PL)
#define PIN_CP    18  // Shift Register Clock (CP)
#define PIN_Q7    19  // Shift Register Data Out (Q7)

#define TX2_PIN   16  // Hardware UART2 TX -> Connect to ESP32-S3 RX (GPIO 1)
#define RX2_PIN   17  // Hardware UART2 RX (Dummy)

#define BAUD_RATE 500000 // Upped to 500k to ensure zero UART FIFO backpressure at 1kHz

const uint8_t AS5600_ADDR = 0x36;
const uint16_t MAX_JUMP = 600;

// Global tracker variables (initialized to 0 initially, will be dynamically seeded on boot)
uint16_t lastX = 0, lastY = 0;
bool sensorsInitialized = false;

TaskHandle_t FlightTaskHandle = NULL;

/* ===========================================================
 * CRC-8 Checksum (Polynomial 0x31)
 * =========================================================== */
inline uint8_t getCRC8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t b = 0; b < len; b++) {
    crc ^= data[b];
    for (uint8_t i = 8; i > 0; i--) {
      if (crc & 0x80) crc = (crc << 1) ^ 0x31;
      else            crc <<= 1;
    }
  }
  return crc;
}

/* ===========================================================
 * AS5600 Hardware Registers Setup
 * =========================================================== */
void configureAS5600Registers(TwoWire &bus) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(0x07); // CONF register MSB
  bus.write(0x00); // Power Normal, No Hysteresis
  bus.write(0x3C); // Fast Filter Threshold 6 LSB
  bus.endTransmission();
}

/* ===========================================================
 * Direct Raw Angle Reader (For Clean Boot Initialization)
 * =========================================================== */
uint16_t readRawAngleDirect(TwoWire &bus) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(0x0E); // ANGLE register MSB
  if (bus.endTransmission() != 0) return 0;

  if (bus.requestFrom(AS5600_ADDR, (uint8_t)2) == 2) {
    return ((bus.read() << 8) | bus.read()) & 0x0FFF;
  }
  return 0;
}

/* ===========================================================
 * Safe I2C Angle Reader with Timeout Guard
 * =========================================================== */
uint16_t readValidatedAngle(TwoWire &bus, uint16_t &lastVal) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(0x0E); // ANGLE register MSB
  if (bus.endTransmission() != 0) return lastVal; // Bus drop protection

  uint8_t bytesRead = bus.requestFrom(AS5600_ADDR, (uint8_t)2);
  if (bytesRead == 2) {
    uint16_t raw = ((bus.read() << 8) | bus.read()) & 0x0FFF;

    // If sensors haven't been seeded yet, snap directly to the first valid read
    if (!sensorsInitialized) {
      lastVal = raw;
      return lastVal;
    }

    // 1. Shortest distance across 12-bit circular space (0..4095)
    int16_t diff = (int16_t)raw - (int16_t)lastVal;
    if (diff > 2048)  diff -= 4096;
    if (diff < -2048) diff += 4096;

    // 2. Anti-Spike Filter
    if (abs(diff) > MAX_JUMP) return lastVal;

    // 3. Anti-Jitter Deadband
    if (abs(diff) <= 2) return lastVal;

    // 4. Exponential Moving Average (EMA) Smoothing (alpha = 0.25)
    int16_t smoothedDiff = (int16_t)(diff * 0.25f);
    int32_t newPos = (int32_t)lastVal + smoothedDiff;

    if (newPos >= 4096) newPos -= 4096;
    if (newPos < 0)     newPos += 4096;

    lastVal = (uint16_t)newPos;
    return lastVal;
  }

  return lastVal;
}

/* ===========================================================
 * Fast Shift-Register Button Reader (Portable IDF Driver Calls)
 * =========================================================== */
inline uint32_t readButtons() {
  uint32_t data = 0;

  // Latch parallel inputs: Pulse PL LOW -> HIGH
  gpio_set_level((gpio_num_t)PIN_PL, 0);
  esp_rom_delay_us(1);
  gpio_set_level((gpio_num_t)PIN_PL, 1);
  esp_rom_delay_us(1);

  // Read 32 bits (MSB-first)
  for (int i = 0; i < 32; i++) {
    if (gpio_get_level((gpio_num_t)PIN_Q7)) {
      data |= (1UL << (31 - i));
    }

    // Pulse Shift Clock (CP) HIGH -> LOW
    gpio_set_level((gpio_num_t)PIN_CP, 1);
    esp_rom_delay_us(1);
    gpio_set_level((gpio_num_t)PIN_CP, 0);
    esp_rom_delay_us(1);
  }

  return data;
}

/* ===========================================================
 * FlightLoop Task (Core 1 Real-Time Thread)
 * =========================================================== */
void FlightLoopTask(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(1); // 1 ms target cycle

  uint8_t packet[10];
  packet[0] = 0xAA; // Fixed Sync Header Byte

  for (;;) {
    // 1. Read I2C Angles
    uint16_t x = readValidatedAngle(Wire,  lastX);
    uint16_t y = readValidatedAngle(Wire1, lastY);

    // Mark sensors as successfully initialized after the first run pass
    if (!sensorsInitialized) {
      sensorsInitialized = true;
    }

    // 2. Read 32 Digital Buttons
    uint32_t btns = readButtons();

    // 3. Assemble 10-byte Frame
    packet[1] = (uint8_t)(x >> 8);
    packet[2] = (uint8_t)(x & 0xFF);
    packet[3] = (uint8_t)(y >> 8);
    packet[4] = (uint8_t)(y & 0xFF);
    packet[5] = (uint8_t)(btns >> 24);
    packet[6] = (uint8_t)(btns >> 16);
    packet[7] = (uint8_t)(btns >> 8);
    packet[8] = (uint8_t)(btns & 0xFF);
    packet[9] = getCRC8(&packet[1], 8);

    // 4. Send frame to ESP32-S3 Receiver
    Serial2.write(packet, 10);

    // Maintain strict 1 ms cycle delay
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

/* ===========================================================
 * Setup Initialization
 * =========================================================== */
void setup() {
  // 1. Turn off Radios to stop core interrupt jitter
  btStop();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  esp_wifi_stop();

  // 2. Hardware UART2 Setup (Baud: 500,000)
  Serial2.begin(BAUD_RATE, SERIAL_8N1, RX2_PIN, TX2_PIN);
  Serial2.setTxBufferSize(512);

  // 3. GPIO Setup for 74HC165
  gpio_reset_pin((gpio_num_t)PIN_PL);
  gpio_reset_pin((gpio_num_t)PIN_CP);
  gpio_reset_pin((gpio_num_t)PIN_Q7);

  gpio_set_direction((gpio_num_t)PIN_PL, GPIO_MODE_OUTPUT);
  gpio_set_direction((gpio_num_t)PIN_CP, GPIO_MODE_OUTPUT);
  gpio_set_direction((gpio_num_t)PIN_Q7, GPIO_MODE_INPUT);

  gpio_set_level((gpio_num_t)PIN_CP, 0);
  gpio_set_level((gpio_num_t)PIN_PL, 1);

  // 4. Dual I2C Bus Setup (400 kHz)
  Wire.begin(21, 22);
  Wire1.begin(32, 33);
  Wire.setClock(400000);
  Wire1.setClock(400000);

  // Set I2C timeouts (10 ms) so a loose wire won't freeze the FreeRTOS task
  Wire.setTimeOut(10);
  Wire1.setTimeOut(10);

  // CRITICAL FIX: Give the AS5600 hardware encoders 150ms to boot up and stabilize
  vTaskDelay(pdMS_TO_TICKS(150));

  configureAS5600Registers(Wire);
  configureAS5600Registers(Wire1);

  // Pre-seed tracking variables directly from actual hardware registers on boot
  // Prevents defaulting to hardcoded 2048 mid-points before the first loop pass
  lastX = readRawAngleDirect(Wire);
  lastY = readRawAngleDirect(Wire1);

  // 5. Start Telemetry Task on Core 1
  xTaskCreatePinnedToCore(
    FlightLoopTask,
    "FlightTask",
    4096,
    NULL,
    24,
    &FlightTaskHandle,
    1
  );
}

void loop() {
  vTaskDelete(NULL); // Delete main task thread
}
