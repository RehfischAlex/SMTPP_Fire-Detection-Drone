<img width="4000" height="3000" alt="20260625_151349" src="https://github.com/user-attachments/assets/c2e81226-c46a-452d-b507-5c44d1c33d21" />[README.md](https://github.com/user-attachments/files/28141427/README.md)
<div align="center">

# SMTPP — Airborne Fire Detection Payload

**Real-time fire detection for drone platforms using YOLOv8, embedded sensor fusion, and MQTT telemetry**

![Python](https://img.shields.io/badge/Python-3.11-blue?logo=python)
![C++](https://img.shields.io/badge/C%2B%2B-Arduino-00979D?logo=arduino)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-purple)
![MQTT](https://img.shields.io/badge/MQTT-HiveMQ-orange)
![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%205%20%2B%20ESP32-red)

*Built for ENG30002 — Swinburne University of Technology*

</div>

---

## Overview

SMTPP is a fire detection payload designed to be mounted on a drone. It fuses computer vision (dual YOLOv8 models) with hardware sensor readings (IR, temperature, GPS) to detect, confirm, and alert on fire events in real time from the air.

The system runs across three devices: a **Raspberry Pi 5** running the ML pipeline and state machine, an **ESP32** handling all hardware I/O and sensor telemetry, and a **desktop backend** for operator monitoring and control — all connected over MQTT.

In plain terms: this is a drone-mounted system that watches for fires from the air. It runs a camera and heat sensors, confirms a fire is real (not sunlight or a reflection), then sends an alert with GPS coordinates back to a ground operator, all in real time, without a person watching the footage.

<div align="center">
<<img width="4000" height="3000" alt="20260625_151349" src="https://github.com/user-attachments/assets/a830957d-6216-418a-b559-216a0af325af" />>
</div>

---

## Architecture

```
┌─────────────────────────────────────────┐           ┌────────────────────────┐
│             Raspberry Pi 5              │   MQTT    │    Desktop Backend     │
│                                         │◄─────────►│                        │
│  ┌─────────────────┐  ┌─────────────┐   │           │  backend_comms.py      │
│  │ fire_system_SM  │  │  comms.py   │   │           │                        │
│  │                 │  │             │   │           │  • Fire alerts         │
│  │  FSM (6 states) │  │  MQTT ◄────►│   │           │  • Image display       │
│  │  YOLOv8 x2      │  │  Serial     │   │           │  • Sensor telemetry   │
│  │  Watchdog       │  │  Bridge     │   │           │  • Gimbal control      │
│  │  Auto-recovery  │  └──────┬──────┘   │           │  • Manual capture      │
│  └─────────────────┘         │ USB      │           └────────────────────────┘
└─────────────────────────────-┼──────────┘
                               │
                    ┌──────────▼──────────┐
                    │        ESP32        │
                    │                     │
                    │  SensorCode.ino     │
                    │                     │
                    │  • IR sensor (avg)  │
                    │  • GPS (TinyGPS++)  │
                    │  • Hotswap sensors  │
                    │  • Gimbal servos    │
                    │  • HW watchdog      │
                    │  • HAL abstraction  │
                    └─────────────────────┘
```

---

## Key Features

### Machine Learning
- **Dual YOLOv8n pipeline** — classifier (fire/no-fire) + detector (bounding boxes) run in series, requiring both to agree before alerting. Reduces false positives significantly over single-model approaches.
- **Streak-based confirmation** — fire must be detected across N consecutive frames before state progresses. Configurable via `FRAMES_REQUIRED`.
- **Inference resolution scaling** — YOLO runs at 320×240 internally, full 640×480 frame used for image saving. 4× reduction in inference compute with minimal accuracy impact.
- **State-gated inference** — ML pipeline only runs in `scanning` and `possible_fire` states. Paused during `alerting`, `fire_detected`, and `fault`. ~50% CPU reduction in normal operation.
- **Optional sensor fusion** — `FusionSystem` subclass gates fire confirmation on IR/temperature thresholds in addition to vision. Both must agree to progress state.

### Embedded Systems
- **6-state FSM** — `init`, `scanning`, `possible_fire`, `fire_detected`, `alerting`, `fault` with named transitions, entry callbacks, and `ignore_invalid_triggers`.
- **Software watchdog** — background thread monitors main loop heartbeat. Triggers `fault` on stall, starts auto-recovery with configurable retry count.
- **Hardware watchdog** — ESP32 `esp_task_wdt` with 5s timeout and `trigger_panic=true`. A genuine firmware lockup produces a crash dump.
- **Fault auto-recovery** — camera reinitialisation retried up to N times with `threading.Event` to unstick the main loop. System returns to `scanning` without operator intervention.
- **Thread-safe camera access** — `_camera_lock` + local `cap_ref` pattern. Lock held only for reference grab, not during blocking `capture_array()`.
- **HAL abstraction (ESP32)** — all hardware calls go through the `HAL` namespace. Driver logic is portable and testable without real hardware.
- **`ISensorModule` interface** — pure virtual interface for all ESP32 sensor drivers with `value()` method. New sensor types require no changes to telemetry or hotswap logic.

### Telemetry & Comms
- **MQTT over HiveMQ** — sensor data, fire alerts, images, and drone status published with appropriate QoS levels.
- **GPS fix freshness** — coordinates only published if fix age is under 10 seconds. `gps_age_ms` and `gps_fresh` included in every telemetry packet.
- **Sensor hotswap** — ESP32 identifies connected sensors at boot via ADC fingerprinting. DHT11, DHT22, DS18B20, flame sensor, IR module all supported. No firmware changes required for different sensor configurations.
- **Pydantic schema validation** — all incoming serial JSON validated against typed `SensorReading` model before use. Bad payloads rejected with structured log error.
- **QoS-aware publishing** — telemetry at QoS 0 (fire-and-forget), alerts and images at QoS 1 (acknowledged), with 2s publish timeout to prevent main loop blocking.

---

## State Machine

```
                    ┌─────────────────────────────────────────────────────┐
                    │                                               cooldown_passed
                    ▼                                                      │
init ──start──► scanning ──fire_seen──► possible_fire ──streak_hit──► fire_detected ──alert_sent──► alerting
                    ▲                        │
                    └────── streak_reset ────┘

                    any state ──fault──► fault ──(auto-recovery)──► scanning
```

| State | Description | Inference |
|---|---|---|
| `scanning` | Camera active, checking every 2nd frame | ✅ Every 2nd frame |
| `possible_fire` | Building confirmation streak | ✅ Every frame |
| `fire_detected` | Saving image, publishing alert | ❌ Paused |
| `alerting` | Waiting out cooldown | ❌ Paused |
| `fault` | Recovery in progress | ❌ Paused |

---

## MQTT Topics

| Topic | Direction | QoS | Payload |
|---|---|---|---|
| `fire/sensors/smtpp` | Pi → Desktop | 0 | IR, GPS, temp, servo pos, heap metrics, GPS age |
| `fire/image/smtpp` | Pi → Desktop | 1 | Base64-encoded JPEG |
| `fire/alert/smtpp` | Pi → Desktop | 1 | Confidence, timestamp, full sensor snapshot |
| `fire/status/smtpp` | Pi → Desktop | 1 | `ONLINE`, `CAMERA_FAULT`, `RECOVERED`, etc. |
| `fire/gimbal/smtpp` | Desktop → Pi | 0 | Single char: `w`/`a`/`s`/`d` |
| `fire/capture/smtpp` | Desktop → Pi | 1 | Trigger manual photo capture |

**Alert payload:**
```json
{
  "status": "FIRE_DETECTED",
  "confidence": 0.87,
  "timestamp": 1776906372,
  "sensor_data": {
    "ir": 4095,
    "temp": 38.5,
    "lat": -37.8136,
    "lng": 144.9631,
    "gps_fresh": true,
    "gps_age_ms": 1200,
    "servo_x": 90,
    "servo_y": 90,
    "timestamp": 1776906372
  }
}
```

---

## Hardware

| Component | Details |
|---|---|
| Raspberry Pi 5 | 4GB+, running Python 3.11 |
| Camera | OV5647 on CAM1 port, 640×480 RGB888 |
| ESP32 | Connected via USB serial, 115200 baud |
| IR sensor | Fixed on GPIO27, 5-sample averaged ADC |
| GPS | UART2 (GPIO16/17), 9600 baud, TinyGPS++ |
| Hotswap sensors | 4 slots: DHT11/22, DS18B20, flame sensor, IR module |
| Gimbal | 2× servo on GPIO18/19, ±15° per command |

---

## Quickstart

### Dependencies

**Raspberry Pi:**
```bash
pip install ultralytics paho-mqtt pyserial transitions pydantic opencv-python --break-system-packages
```

**Desktop:**
```bash
pip install paho-mqtt
```

**ESP32 Arduino libraries:**
`TinyGPS++`, `ArduinoJson`, `ESP32Servo`, `DHT sensor library`, `OneWire`, `DallasTemperature`

### Configuration

Edit `pi/config.py`:
```python
BROKER               = "broker.hivemq.com"   # replace with private broker for production
PORT                 = 1883
SERIAL_PORT          = "/dev/ttyUSB0"
CLASSIFY_MODEL_PATH  = "runs/classify/fire_detector_v15/weights/best.pt"
DETECT_MODEL_PATH    = "runs/detect/fire_detector_detect_v1/weights/best.pt"
DETECT_CONF          = 0.60
CLASSIFY_CONF        = 0.90
FRAMES_REQUIRED      = 3
PHOTO_COOLDOWN       = 15
WATCHDOG_TIMEOUT     = 5
FAULT_RECOVERY_DELAY = 10
FAULT_MAX_RETRIES    = 5
FIRE_CLASS_NAME      = "fire"
IR_THRESHOLD         = 1000   # for FusionSystem only
TEMP_THRESHOLD       = 40     # for FusionSystem only
```

### Deploy and Run

```powershell
# From Windows — deploy to Pi
scp -r "path\to\pi\" user@pi5.local:~/SMTPP_transport
```

```bash
# On Pi — base system
cd ~/SMTPP_transport
python fire_system_SM.py

# On Pi — with sensor fusion
python fusion.py
```

```bash
# On desktop — operator backend
cd backend/
python backend_comms.py
```

**Backend controls:**

| Key | Action |
|---|---|
| `w` / `s` / `a` / `d` | Gimbal up / down / left / right |
| `p` | Trigger manual photo capture |
| `q` | Quit |

---

## Model Training

Models were trained on a custom fire image dataset. Training scripts are included.

```bash
# Train classifier (YOLOv8n-cls, 30 epochs, 224px)
python classification.py

# Train detector (YOLOv8n, 50 epochs, 640px)  
python detection.py
```

Trained weights are in `runs/` and referenced by `config.py`. No retraining needed for standard use.

---

## Sensor Fusion

`fusion.py` extends `FireDetectionSystem` with sensor-gated detection. Fire is only confirmed if the vision pipeline agrees **and** either IR or temperature exceeds threshold. Useful in environments with visual false positives (reflections, sunlight).

```bash
python fusion.py
```

---

## ESP32 Hotswap Bus

Four sensor slots are identified at boot via ADC fingerprinting:

| Sensor | ADC Band | `value()` |
|---|---|---|
| DHT11 | 150–287 | Temperature °C |
| DHT22 | 416–616 | Temperature °C |
| DS18B20 | 1707–1907 | Temperature °C |
| Flame sensor | 2425–2625 | Raw ADC (lower = more flame) |
| IR module | 3552–3752 | Raw ADC |

Slot readings are published in every telemetry packet under `slots[].value`. No firmware changes required for different sensor configurations.

---

## Repository Structure

```
SMTPP transport/
├── pi/
│   ├── fire_system_SM.py     # Main system — FSM, ML pipeline, watchdog, recovery
│   ├── fusion.py             # Sensor fusion subclass
│   ├── comms.py              # MQTT + serial comms manager
│   ├── config.py             # All configuration constants
│   ├── classification.py     # YOLOv8 classifier training
│   ├── detection.py          # YOLOv8 detector training
│   └── runs/                 # Trained model weights
├── backend/
│   ├── backend_comms.py      # Desktop operator backend
│   └── backend_config.py
└── esp32_sensor_code/
    └── SensorCode/SensorCode/
        └── SensorCode.ino    # ESP32 firmware
```

---

## Known Limitations

- **Public MQTT broker** — `broker.hivemq.com:1883` is unauthenticated. Anyone who knows the topic names can subscribe or inject commands. Production deployment requires TLS and a private broker.
- **GPS fix latency** — cold start GPS fix can take 30–60 seconds. Coordinates are withheld until fix is valid and fresh.
- **No persistent logging** — fault events and detection history are not persisted to disk. A future improvement would be InfluxDB time-series storage with Grafana replay.

---

## Tech Stack

| Layer | Technology |
|---|---|
| ML inference | YOLOv8n (classify + detect), Ultralytics |
| Computer vision | OpenCV, picamera2 |
| State machine | `transitions` library |
| Data validation | Pydantic v2 |
| Messaging | paho-mqtt, HiveMQ |
| Embedded runtime | Arduino/ESP-IDF, FreeRTOS |
| Sensor drivers | TinyGPS++, ArduinoJson, DHT, DallasTemperature |

---

<div align="center">

*ENG30002 — Swinburne University of Technology — 2026*

</div>
