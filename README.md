# DIY-HOTAS

A home-built **HOTAS** (Hands On Throttle And Stick) flight stick for *War Thunder*, *DCS World* and other flight simulators. It has a 3D-printed F-16-style grip, magnetic X/Y sensors and a separate USB box that shows up on the PC as a standard gamepad.

<p align="center">
  <img src="F16-Joystick%20Photos/IMG_7844.jpeg" alt="DIY-HOTAS stick, side view" width="32%">
  <img src="F16-Joystick%20Photos/IMG_7841.jpeg" alt="DIY-HOTAS stick, front view" width="32%">
  <img src="F16-Joystick%20Photos/IMG_7854.jpeg" alt="DIY-HOTAS stick with the USB receiver box" width="32%">
</p>

> **Status:** working prototype (v1), last updated August 2026. A commercial redesign (v2: custom PCBs, STM32 microcontrollers, original grip design) is under way in a separate private repository. The F-16 look in this v1 is a personal replica, not a product.

---

## How it works

The stick and the PC interface are two separate boards connected by a cable. The stick reads everything and streams it out over a serial line. The receiver turns that stream into a USB gamepad.

```mermaid
flowchart LR
  subgraph STICK["Stick (ESP32 devkit)"]
    AS1["AS5600 X axis<br/>I2C bus 0"] --> MCU1
    AS2["AS5600 Y axis<br/>I2C bus 1"] --> MCU1
    SR["4x 74HC165 shift registers<br/>up to 32 buttons"] --> MCU1["ESP32<br/>anti-spike + EMA filter"]
  end
  MCU1 -- "UART, 10-byte frame + CRC-8" --> MCU2
  subgraph RX["USB receiver (ESP32-S3)"]
    MCU2["ESP32-S3<br/>calibration, deadzone, HID mapping"]
    LED["RGB status LED"]
    MCU2 --> LED
  end
  MCU2 -- "Native USB HID gamepad" --> PC(["PC / simulator"])
```

### Telemetry frame (stick → receiver)

| Byte | Content |
|---|---|
| 0 | Sync byte `0xAA` |
| 1–2 | X angle, 12 bit (AS5600), big-endian |
| 3–4 | Y angle, 12 bit (AS5600), big-endian |
| 5–8 | 32 button bits |
| 9 | CRC-8 (polynomial `0x31`) over bytes 1–8 |

The receiver drops stale bytes so the gamepad always shows the newest frame. If a frame's sync byte is wrong it moves forward one byte at a time until it finds the next `0xAA`, and it counts CRC errors and lost frames for diagnostics.

### Main features

- **Magnetic axes:** two AS5600 sensors on separate I2C buses at 400 kHz, with the chip's own slow filter and hysteresis switched on.
- **Signal cleaning (stick):** handles the 0–4095 wrap-around, rejects spikes over 600 counts, ignores changes of 2 counts or less at rest, and smooths with an exponential moving average (α = 0.25).
- **Calibration (receiver):** min/center/max per axis, separate scaling on each side of center, a deadzone, and switches to invert or swap the axes.
- **Native USB HID:** the ESP32-S3 shows up as "ESP32-S3 HOTAS Controller". No drivers needed on Windows.
- **Power saving:** if no frame arrives for 60 s, the receiver releases all inputs, turns its LED dim orange and enters deep sleep. It wakes up when the stick starts sending again.
- **Status LED:** blue at start-up, dim orange while asleep.

---

## Repository contents

| Path | What it is |
|---|---|
| `Joystick - Devkit/JoystickController/JoystickESP32-TestBench.ino` | **Stick firmware** (ESP32). Reads the sensors and buttons, sends the UART frame and prints a 10 Hz diagnostic line over USB serial. |
| `esp32-receiver/esp32S3-receiver.ino` | **Receiver firmware** (ESP32-S3). Validates the frame, applies calibration and sends the USB gamepad report. |
| `Joystick - Devkit/JoystickController/JoystickController.ino` | Currently an identical copy of the receiver firmware. |
| `LeonardoJoystick.ino` | First version: Arduino Leonardo with analog axes, one 74HC165 chain (17 buttons) and the `Joystick` library. Kept for reference. |
| `F16-Joystick Photos/` | Photos of the built prototype. |

---

## Build and flash

Both sketches use the **Arduino IDE** (or `arduino-cli`) with the **esp32 board package by Espressif** (version 3.x, which provides `rgbLedWrite`).

**Stick (ESP32 devkit)**

1. Open `JoystickESP32-TestBench.ino` and select an ESP32 board (e.g. *ESP32 Dev Module*).
2. Wiring used in the code:

   | Signal | GPIO |
   |---|---|
   | X-axis AS5600 SDA / SCL | 21 / 22 |
   | Y-axis AS5600 SDA / SCL | 32 / 33 |
   | 74HC165 PL / CP / Q7 | 13 / 18 / 19 |
   | UART TX to receiver | 16 |

3. Flash it and open the serial monitor at 115200 baud to see the raw and filtered axes and the button bits.

**Receiver (ESP32-S3)**

1. Open `esp32S3-receiver.ino` and select *ESP32S3 Dev Module* with **USB Mode: USB-OTG (TinyUSB)**.
2. Connect stick GPIO 16 (TX) to receiver GPIO 1 (RX), plus a common GND.
3. Set `RGB_PIN` to 48 or 38, depending on your ESP32-S3 board variant.
4. Flash it, then check the gamepad in Windows (`joy.cpl`, "Set up USB game controllers").

### Calibrating

Move the stick to its limits while watching the `[RAW SENSORS]` values in the receiver's serial monitor. Copy them into `X_MIN / X_CENTER / X_MAX` and `Y_MIN / Y_CENTER / Y_MAX`, then flash again. If an axis moves the wrong way, use `INVERT_X`, `INVERT_Y` or `SWAP_AXES`.

> ⚠️ **Check the baud rates before flashing:** the stick sends at **250000** baud (`Serial2.begin(250000, …)`) and the receiver listens at **500000** (`BAUD_RATE`). Both must be the same, or the receiver will see only CRC errors and lost frames.

---

## Lessons learned (input for v2)

| Area | v1 issue | Direction for v2 |
|---|---|---|
| Microcontroller | Generic devkits: large and not specialized | Custom PCB with a dedicated MCU |
| Inputs | Shift-register + Schmitt-trigger chain: big footprint, non-zero standby current | MCU inside the grip, debounce in firmware |
| Wiring | ~64 wires from the grip to the base | A few-wire bus from grip to base |
| Connectors | Audio jacks short out when unplugged | Keyed, locking connectors safe to hot-plug |
| Mechanics | Undersized springs and friction; X/Y feel uneven | Rebalanced gimbal with bearings |
| Lighting | None | Dimmable green cockpit lighting |

## Author

**Camilo Herrera** ([@Kurten-rep](https://github.com/Kurten-rep)), Electronic Engineering, Universidad El Bosque.
