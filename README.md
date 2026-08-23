# ESP32-CAM AI Object-Tracking Robot

An autonomous robot that uses Google Gemini's vision API to locate and navigate toward any named object — powered entirely by an ESP32-CAM and an ESP8266. No PC required during operation.

---

## Overview

Once powered on, the robot operates fully standalone. The ESP32-CAM handles everything: capturing frames, calling the Gemini API over Wi-Fi, interpreting the bounding box response, and issuing motor commands via UART. The ESP8266 sits downstream, translating those UART commands into servo pulses for the drive motors. A laptop is only needed if you want to observe the debug stream — otherwise, just plug in power and give it a target.

```
[ ESP32-CAM ]  ──UART──▶  [ ESP8266 ]  ──PWM──▶  [ Motors ]
      │
      └──Wi-Fi──▶ Gemini Vision API
```

---

## How It Works

### 1. ESP32-CAM (`esp32-cam14TX_MAX_LOGGED.ino`)

This is the brain. On startup it connects to Wi-Fi, initialises the camera at QVGA (320×240), and opens a TCP socket on port 4242. When a client connects and sends a target string (e.g. `cup`), a FreeRTOS task launches on Core 0:

**Search loop (up to `MAX_ATTEMPTS` = 8):**

1. **Capture** — grab the freshest JPEG frame from the camera buffer.
2. **Base64-encode** the frame and build a multipart JSON request.
3. **Call Gemini** (`gemini-3.5-flash-lite`) with a strict prompt demanding a single JSON object containing `found`, `confidence`, and normalised bounding box coordinates (`ymin`, `xmin`, `ymax`, `xmax` in 0–1000 space).
4. **Parse** — if `found=true` and `confidence ≥ 0.70`, compute the object's horizontal centre pixel from the bounding box.
5. **Align** — calculate the angular error (`offset = centre_x − 160`) and execute a proportional turn using pulsed motor commands over UART (`{speed}x{speed}\n` format). Two alignment passes are performed to reduce overshoot.
6. **Drive forward** for 1.5 s toward the target.
7. If not found, rotate left 800 ms and retry.

All status messages and the raw Gemini JSON are streamed back to the TCP client in real time for monitoring.

**Key tuning constants:**

| Constant | Default | Purpose |
|---|---|---|
| `CONFIDENCE_THRESHOLD` | 0.70 | Minimum confidence to act on a detection |
| `CENTER_TOLERANCE_PX` | 30 px | Dead-band before a turn is executed |
| `PIXELS_PER_SEC_ROTATE` | 391 px/s | Calibration factor for turn-duration calculation |
| `MAX_PULSE_MS` | 300 ms | Maximum single motor pulse to avoid overshooting |
| `FORWARD_TIME_MS` | 1500 ms | Duration of the forward drive after alignment |
| `JPEG_QUALITY` | 20 | Lower = smaller payload = faster API round-trip |

---

### 2. ESP8266 Motor Controller (`esp8266RX.ino`)

A minimal, WiFi-off firmware that listens on hardware serial at 115 200 baud and drives two continuous-rotation servos. Commands arrive as:

```
<s1>x<s2>\n
```

where `s1` and `s2` are signed speed offsets (−500 to +500) centred on the 1500 µs servo stop pulse. The ESP8266 clamps, converts, and writes the microsecond values to the servo library. A 1 s idle timeout automatically stops the motors if the UART link drops — a critical safety feature for a wireless system.

WiFi is fully disabled (`WiFi.forceSleepBegin()`) to eliminate interference and free CPU cycles for serial processing.

---

### 3. Debug Monitor (`viewlogs.py`)

An optional PC-side tool for development and tuning. It connects to the ESP32-CAM's TCP socket, receives the interleaved debug stream, and:

- Decodes and displays each JPEG frame with OpenCV.
- Overlays the Gemini bounding box and confidence score on the frame in real time.
- Prints the raw Gemini JSON response to the terminal.

This is purely for observability — the robot runs identically without it.

---

## Hardware

- **ESP32-CAM** (AI-Thinker) — main controller + camera
- **ESP8266** (any variant with hardware serial) — motor controller
- Two continuous-rotation servos (or ESC-driven DC motors)
- UART wire between ESP32-CAM TX (GPIO 14) → ESP8266 RX

---

## Setup

1. Flash `esp32-cam14TX_MAX_LOGGED.ino` to the ESP32-CAM after setting your `WIFI_SSID`, `WIFI_PASSWORD`, and `GEMINI_API_KEY`.
2. Flash `esp8266RX.ino` to the ESP8266.
3. Wire ESP32-CAM GPIO 14 (TX) to ESP8266 RX. Ensure shared GND.
4. Power both boards. The robot is ready within ~5 s of boot.
5. *(Optional)* Run `viewlogs.py` on a PC on the same network to monitor detections live.

---

## Dependencies

**ESP32-CAM firmware:**
- Arduino ESP32 core
- `ArduinoJson`
- `esp_camera`, `mbedtls/base64` (included in ESP32 core)

**Python monitor:**
- `opencv-python`
- `numpy`

---

## Notes

- The camera is configured with a 180° hardware flip (`hmirror` + `vflip`) to account for a physically inverted mount — remove those two lines if your camera faces the correct way up.
- `COMMAND_REPEAT = 4` sends each motor command four times in quick succession to compensate for any UART byte loss.
- The Gemini prompt uses `temperature=0` and requests confidence ≥ 0.75 self-assessment to suppress hallucinated detections.
