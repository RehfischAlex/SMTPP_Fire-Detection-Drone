# SMTPP — Sustainable Modular Telemetry Payload Project

> A sub-AUD$250 open-source drone-attachable fire detection pod. A low-cost alternative to commercial systems costing orders of magnitude more (USD$5,000–$50,000).

Built as part of ENG30002 Engineering Technology and Society — Swinburne University of Technology, S1 2026.

---

## System Architecture

```
ESP32 ──USB Serial (JSON @ 115200 baud)──► Raspberry Pi 5
                                                ├── YOLOv8 ML inference
                                                ├── Enviro HAT readings
                                                └── MQTT ──► Desktop App
Pi Camera (CSI) ──────────────────────────────► Raspberry Pi 5
```

---

## Hardware

| Component | Purpose |
|---|---|
| Raspberry Pi 5 | ML inference, camera, MQTT, Enviro HAT |
| ESP32-WROOM-32 | Sensor reading, serial comms, gimbal control |
| Pi Camera Module (OV5647) | Visual fire detection input |
| IR Flame Sensor (pin 34) | Analog fire trigger |
| NEO-6M GPS | Detection location data |
| DHT22 | Temperature + humidity |
| 2x Servos (pins 18/19) | Gimbal pan/tilt |
| Pimoroni Enviro HAT | Ambient environmental sensing on Pi |
| 1550mAh 4S LiPo | Dedicated pod power supply |
| DS2401 Silicon Serial Chips | Sensor module auto-identification |

---

## Repository Structure

```
SMTPP/
├── fire_system_OOP.py       # Vision-only fire detection (main system)
├── fusion.py                # Vision + IR + temp multi-sensor fusion
├── comms.py                 # Pi-side MQTT publisher + gimbal subscriber
├── classification.py        # YOLOv8 classification model training script
├── detection.py             # YOLOv8 detection model training script
├── esp32_sensors/
│   └── esp32_sensors.ino    # ESP32 firmware
├── BackEndMQTT/
│   └── comms.py             # Desktop app MQTT subscriber
├── runs/
│   ├── classify/fire_detector_v15/weights/best.pt
│   └── detect/fire_detector_detect_v1/weights/best.pt
├── fire_photos/             # Auto-saved fire detection images
└── current_frame/           # Manual capture images (P key)
```

---

## ML Pipeline

Two YOLOv8 nano models run simultaneously on every frame:

| Model | Architecture | Dataset | Val Accuracy |
|---|---|---|---|
| Classification | YOLOv8n-cls | Forest Fire Dataset (1,520 images) | 100% |
| Detection | YOLOv8n | Mytest v2 Roboflow (2,384 images) | — |

**Fusion logic:**
- Both models must agree (classification label = `fire` AND detection box present) for 3 consecutive frames before an alert triggers
- Confidence thresholds: 90% classification, 60% detection
- `fusion.py` adds IR flame sensor + DHT22 temp as additional confirmation layers

**Alert statuses:**
- `FIRE_DETECTED` — 3 consecutive frame agreement, MQTT alert + image published
- `POSSIBLE_FIRE` — classification agrees, detection does not
- `SAFE` — no fire detected

---

## MQTT Topics

All topics namespaced under `/smtpp`:

| Topic | Direction | Payload |
|---|---|---|
| `fire/alert/smtpp` | Pi → App | `{status, confidence, timestamp, sensor_data}` |
| `fire/image/smtpp` | Pi → App | Base64 encoded JPEG |
| `fire/sensors/smtpp` | Pi → App | Raw ESP32 sensor data |
| `fire/gimbal/smtpp` | App → Pi → ESP32 | Single char `w/a/s/d` |

---

## ESP32 Serial Protocol

ESP32 sends JSON over USB serial at 115200 baud every 500ms:

```json
{"ir": 0, "lat": -37.813600, "lng": 144.963100, "gps_valid": true}
```

Gimbal commands received from Pi as single characters:
- `w` — tilt up
- `s` — tilt down
- `a` — pan left
- `d` — pan right

---

## Setup

### Pi / Desktop (Python 3.11+)

```bash
pip install ultralytics opencv-python pyserial paho-mqtt numpy matplotlib
```

### Arduino Libraries (via Library Manager)

- TinyGPS++
- ArduinoJson
- ESP32Servo

### Running

**Vision only:**
```bash
python fire_system_OOP.py
```

**Multi-sensor fusion:**
```bash
python fusion.py
```

**Desktop backend:**
```bash
python BackEndMQTT/comms.py
```

---

## Key Controls

| Key | Action |
|---|---|
| `Q` | Quit |
| `P` | Manual capture + publish |
| `C` | Clear fire_photos and current_frame folders |

---

## Key Design Decisions

- **USB Serial over WiFi for ESP32** — eliminates RF interference from drone motors and ESCs
- **Dual model fusion** — classification alone cannot localise fire in frame; detection alone has higher false positive rate
- **Temporal filtering (3 frames)** — prevents single-frame false positives
- **Dedicated LiPo** — fully independent power, does not affect drone flight battery
- **DS2401 chips** — enables sensor module auto-identification on boot, supports modular design
- **AMG8833 thermal array** — deferred, identified as future modular upgrade

---

## Team

| Name | Role |
|---|---|
| Alex Rehfisch | ML fire detection, communications, ESP32 firmware |
| Aiden Kaito | Fire prediction ML |
| Thomas Balmain | Desktop application |
| Ryan Evans | Mechanical, electrical, CAD |
| Logan Archibald | Mechanical, electrical, CAD |

**Supervisor:** Mehran Motamed Ektesabi — Swinburne University of Technology

---

## Budget

| | |
|---|---|
| Target payload cost | < AUD$250 (excluding drone) |
| Compatible drone cost | ~AUD$100 consumer drones |
| Commercial equivalent | USD$5,000–$50,000 |

---

## Demo Day

**8 May 2026** — ENG30002 S1 2026, Swinburne University of Technology
