/* ===========================================================
 * Project: Zero-Latency USB HID HOTAS Receiver (with RGB LED)
 * Platform: ESP32-S3 (Native USB CDC + OTG Dual Enumeration)
 * =========================================================== */

#include "USB.h"
#include "USBHIDGamepad.h"
#include "driver/gpio.h"

// Initialize USB HID Gamepad instance
USBHIDGamepad Gamepad;

// ---------- BOARD HARDWARE CONFIGURATION ----------
#define RX_PIN 1          // GPIO 1 used as Serial1 RX
#define RGB_PIN 48        // Onboard ESP32-S3 WS2812B LED (Change to 38 if using DevKit variant)
#define BAUD_RATE 500000  
#define PACKET_SIZE 10    
#define SLEEP_TIMEOUT_MS 60000

// ---------- AXIS CONFIGURATION SWITCHES ----------
const bool INVERT_X = false;   
const bool INVERT_Y = false;  
const bool SWAP_AXES = false; 

// ---------- CALIBRATION METRICS ----------
const int X_MIN = 2350, X_MAX = 2788, X_CENTER = 2544; 
const int Y_MIN = 2475, Y_MAX = 2898, Y_CENTER = 2682;

// ---------- FILTER & DEADZONE ----------
const float alpha = 0.25;
const int deadzone = 20;

float fX = X_CENTER, fY = Y_CENTER;

// ---------- DIAGNOSTIC METRICS ----------
volatile uint32_t validPackets = 0;
volatile uint32_t crcErrors    = 0;
volatile uint32_t syncLosses   = 0;

/**
 * Sets WS2812B LED Color using built-in Arduino ESP32 driver
 */
void setRGBColor(uint8_t r, uint8_t g, uint8_t b) {
    rgbLedWrite(RGB_PIN, r, g, b);
}

/**
 * Calculates CRC-8 (polynomial 0x31) over payload.
 */
uint8_t getCRC8(const uint8_t *data, uint8_t len) {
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

/**
 * Maps filtered raw ADC values to standard HID signed axes (-127 to +127).
 */
int32_t getCleanHID(float filteredVal, int minV, int cenV, int maxV, bool invert) {
  int32_t raw = (int32_t)filteredVal;
  if (raw < minV) raw = minV;
  if (raw > maxV) raw = maxV;
  
  if (abs(raw - cenV) < deadzone) return 0;

  int32_t cleanStep;
  if (!invert) {
    if (raw < cenV) cleanStep = map(raw, minV, cenV, -127, 0);
    else            cleanStep = map(raw, cenV, maxV, 0, 127);
  } else {
    if (raw < cenV) cleanStep = map(raw, minV, cenV, 127, 0);
    else            cleanStep = map(raw, cenV, maxV, 0, -127);
  }

  if (cleanStep > 127)   cleanStep = 127;
  if (cleanStep < -127)  cleanStep = -127;

  return cleanStep;
}

/**
 * Enters Light Sleep Mode with Orange LED
 */
void enterTelemetryDeepSleep() {
  // 1. Release all HID inputs before sleeping
  for (uint8_t i = 0; i < 32; i++) {
    Gamepad.releaseButton(i);
  }
  Gamepad.leftStick(0, 0);

  Serial.println("\n[POWER] Telemetry lost. Setting LED to DIM ORANGE and entering Deep Sleep...");
  Serial.flush();

  // 2. Set LED to DIM ORANGE (~15% Brightness: R: 38, G: 6, B: 0)
  setRGBColor(38, 6, 0);
  vTaskDelay(pdMS_TO_TICKS(50)); // Allow serial & LED buffers to clear

  // 3. Configure GPIO Wakeup on the RX pin (Falling edge / Start bit)
  // When the transmitter starts sending data, the RX line pulls LOW, waking the MCU.
  esp_sleep_enable_ext0_wakeup((gpio_num_t)RX_PIN, 0); 

  // 4. Enter Deep Sleep (shuts down CPU, RAM, and USB PHY cleanly)
  esp_deep_sleep_start();
}

/**
 * Processing Task pinned to Core 0 (Zero-Drift Hardware Purge Loop)
 */
void ProcessingLoop(void *pvParameters) {
  uint8_t packet[PACKET_SIZE];
  unsigned long lastLogTime = 0;
  unsigned long lastPacketTime = millis();

  // Set initial status color to BLUE on start
  setRGBColor(0, 0, 38);

  // Wait 2 seconds for USB Stack handshake
  vTaskDelay(pdMS_TO_TICKS(2000));

  for (;;) {
    int avail = Serial1.available();

    // Zero-Drift Hardware Backlog Purge
    if (avail > PACKET_SIZE) {
      int bytesToDump = avail - PACKET_SIZE;
      for (int i = 0; i < bytesToDump; i++) {
        Serial1.read();
      }
    }

    // Process when a full frame is available
    if (Serial1.available() >= PACKET_SIZE) {
      if (Serial1.peek() == 0xAA) {
        Serial1.readBytes(packet, PACKET_SIZE);

        // Reset inactivity timer on full frame receipt
        lastPacketTime = millis();

        // Validate CRC-8 Checksum
        if (getCRC8(&packet[1], 8) == packet[9]) {
          //validPackets++;

          // Extract Raw 12-bit AS5600 Axes
          uint16_t raw1 = ((uint16_t)packet[1] << 8) | packet[2];
          uint16_t raw2 = ((uint16_t)packet[3] << 8) | packet[4];

          uint16_t rawX = SWAP_AXES ? raw2 : raw1;
          uint16_t rawY = SWAP_AXES ? raw1 : raw2;

          // Filter & Map to HID Space
          fX = (alpha * (float)rawX) + ((1.0f - alpha) * fX);
          fY = (alpha * (float)rawY) + ((1.0f - alpha) * fY);

          int32_t hidX = getCleanHID(fX, X_MIN, X_CENTER, X_MAX, INVERT_X);
          int32_t hidY = getCleanHID(fY, Y_MIN, Y_CENTER, Y_MAX, INVERT_Y);

          Gamepad.leftStick(hidX, hidY);

          // Delta Button Dispatch (0-Indexed Mapping)
          uint32_t btns = ((uint32_t)packet[5] << 24) |
                          ((uint32_t)packet[6] << 16) |
                          ((uint32_t)packet[7] << 8)  |
                          (uint32_t)packet[8];

          static uint32_t lastBtns = 0;
          if (btns != lastBtns) {
            for (int i = 0; i < 32; i++) {
              uint32_t mask = (1UL << i);
              if ((btns & mask) != (lastBtns & mask)) {
                if (btns & mask) Gamepad.pressButton(i);
                else             Gamepad.releaseButton(i);
              }
            }
            lastBtns = btns;
          }

          // Diagnostics Output (10 Hz)
          if (millis() - lastLogTime >= 100) {
            lastLogTime = millis();
            int currentQueue = Serial1.available();
            Serial.printf("[HID] X: %4d | Y: %4d | BTNs: 0x%08X || [RAW SENSORS] X: %4u | Y: %4u || [STATS] Valid: %u | CRC-Err: %u | Queue: %d B\n",
                          hidX, hidY, btns, rawX, rawY, validPackets, crcErrors, currentQueue);
          }

        } else {
          crcErrors++;
        }
      } else {
        // Realignment Step
        Serial1.read();
        syncLosses++;
      }
    }

    // --- INACTIVITY WATCHDOG ---
    if (millis() - lastPacketTime > SLEEP_TIMEOUT_MS) {
      enterTelemetryDeepSleep();
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void setup() {
  Serial.begin(115200);

  USB.manufacturerName("HOTAS Customs");
  USB.productName("ESP32-S3 HOTAS Controller");

  Gamepad.begin();
  USB.begin();

  Serial1.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, -1);
  Serial1.setRxBufferSize(2048);

  xTaskCreatePinnedToCore(ProcessingLoop, "ProcTask", 4096, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(100));
}
