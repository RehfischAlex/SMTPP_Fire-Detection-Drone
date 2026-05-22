#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <DHT.h>

//  CONFIG

namespace Config {
    constexpr uint32_t BAUD_RATE             = 115200;
    constexpr uint32_t GPS_BAUD              = 9600;
    constexpr uint8_t  GPS_RX_PIN            = 16;
    constexpr uint8_t  GPS_TX_PIN            = 17;
    constexpr uint8_t  IR_PIN                = 34;
    constexpr uint8_t  TEMP_PIN              = 4;
    constexpr uint8_t  SERVO_X_PIN           = 18;
    constexpr uint8_t  SERVO_Y_PIN           = 19;
    constexpr uint8_t  SERVO_MIN             = 0;
    constexpr uint8_t  SERVO_MAX             = 180;
    constexpr uint8_t  SERVO_HOME            = 90;
    constexpr uint8_t  SERVO_STEP            = 15;
    constexpr uint16_t TELEMETRY_INTERVAL_MS = 1500;
    constexpr uint8_t  IR_SAMPLES            = 5;
    constexpr uint8_t  GPS_MIN_CHARS         = 50;
    constexpr uint8_t  CMD_BUFFER_SIZE       = 16;

    // Hotswap
    constexpr uint8_t  SLOT_COUNT            = 4;
    constexpr uint8_t  SLOT_ADC_PINS[SLOT_COUNT]  = { 32, 33, 25, 26 };
    constexpr uint8_t  SLOT_DATA_PINS[SLOT_COUNT] = { 36, 39, 21, 22 };
    constexpr uint16_t INSERT_THRESHOLD      = 200;
    constexpr uint16_t REMOVAL_THRESHOLD     = 50;
    constexpr uint32_t DEBOUNCE_MS           = 50;
    constexpr uint32_t IDENTIFY_TIMEOUT_MS   = 500;
    constexpr uint16_t SENSOR_A_MIN          = 300;
    constexpr uint16_t SENSOR_A_MAX          = 600;
    constexpr uint16_t SENSOR_B_MIN          = 700;
    constexpr uint16_t SENSOR_B_MAX          = 1100;
    constexpr uint16_t SENSOR_C_MIN          = 1200;
    constexpr uint16_t SENSOR_C_MAX          = 1700;
    constexpr uint16_t SENSOR_D_MIN          = 1800;
    constexpr uint16_t SENSOR_D_MAX          = 2400;
}

//  SENSOR TYPE ENUM

enum class SensorType : uint8_t {
    UNKNOWN = 0,
    SENSOR_A,
    SENSOR_B,
    SENSOR_C,
    SENSOR_D,
};

static const char* sensorTypeName(SensorType t) {
    switch (t) {
        case SensorType::SENSOR_A: return "SensorA";
        case SensorType::SENSOR_B: return "SensorB";
        case SensorType::SENSOR_C: return "SensorC";
        case SensorType::SENSOR_D: return "SensorD";
        default:                   return "unknown";
    }
}

//  SLOT STATE MACHINE

enum class SlotState : uint8_t {
    EMPTY,
    DEBOUNCING,
    IDENTIFYING,
    ACTIVE,
};

//  ISR INFRASTRUCTURE

volatile uint8_t  g_insertFlags              = 0;
volatile uint8_t  g_removeFlags              = 0;
volatile uint16_t g_adcSnapshot[Config::SLOT_COUNT] = {};

hw_timer_t* g_adcTimer = nullptr;

void IRAM_ATTR onAdcTimer() {
    for (uint8_t i = 0; i < Config::SLOT_COUNT; i++) {
        uint16_t val = (uint16_t)analogRead(Config::SLOT_ADC_PINS[i]);
        g_adcSnapshot[i] = val;
        if (val > Config::INSERT_THRESHOLD)
            g_insertFlags |= (1u << i);
        else if (val <= Config::REMOVAL_THRESHOLD)
            g_removeFlags |= (1u << i);
    }
}

//  SENSOR SLOT

class SensorSlot {
public:
    explicit SensorSlot(uint8_t index)
        : _index(index), _dataPin(Config::SLOT_DATA_PINS[index]),
          _state(SlotState::EMPTY), _type(SensorType::UNKNOWN),
          _debounceStart(0), _identifyStart(0) {}

    void process(uint16_t adcValue) {
        switch (_state) {
            case SlotState::EMPTY:
                if (adcValue > Config::INSERT_THRESHOLD) {
                    _debounceStart = millis();
                    _state = SlotState::DEBOUNCING;
                }
                break;

            case SlotState::DEBOUNCING:
                if (adcValue <= Config::REMOVAL_THRESHOLD) {
                    _state = SlotState::EMPTY;
                } else if (millis() - _debounceStart >= Config::DEBOUNCE_MS) {
                    _identifyStart = millis();
                    _state = SlotState::IDENTIFYING;
                    _identify(adcValue);
                }
                break;

            case SlotState::ACTIVE:
                if (adcValue <= Config::REMOVAL_THRESHOLD) {
                    Serial.printf("[Slot %u] Module removed (%s)\n", _index, sensorTypeName(_type));
                    _type  = SensorType::UNKNOWN;
                    _state = SlotState::EMPTY;
                }
                break;

            default: break;
        }
    }

    void update() {
        if (_state != SlotState::ACTIVE) return;
        switch (_type) {
            case SensorType::SENSOR_A: _runSensorA(); break;
            case SensorType::SENSOR_B: _runSensorB(); break;
            case SensorType::SENSOR_C: _runSensorC(); break;
            case SensorType::SENSOR_D: _runSensorD(); break;
            default: break;
        }
    }

    SlotState  state() const { return _state; }
    SensorType type()  const { return _type;  }
    uint8_t    index() const { return _index; }

private:
    uint8_t    _index;
    uint8_t    _dataPin;
    SlotState  _state;
    SensorType _type;
    uint32_t   _debounceStart;
    uint32_t   _identifyStart;

    void _identify(uint16_t adcValue) {
        SensorType detected = SensorType::UNKNOWN;
        if      (adcValue >= Config::SENSOR_A_MIN && adcValue <= Config::SENSOR_A_MAX) detected = SensorType::SENSOR_A;
        else if (adcValue >= Config::SENSOR_B_MIN && adcValue <= Config::SENSOR_B_MAX) detected = SensorType::SENSOR_B;
        else if (adcValue >= Config::SENSOR_C_MIN && adcValue <= Config::SENSOR_C_MAX) detected = SensorType::SENSOR_C;
        else if (adcValue >= Config::SENSOR_D_MIN && adcValue <= Config::SENSOR_D_MAX) detected = SensorType::SENSOR_D;

        if (detected != SensorType::UNKNOWN) {
            _type  = detected;
            _state = SlotState::ACTIVE;
            Serial.printf("[Slot %u] Identified: %s (ADC=%u)\n", _index, sensorTypeName(_type), adcValue);
        } else if (millis() - _identifyStart >= Config::IDENTIFY_TIMEOUT_MS) {
            Serial.printf("[Slot %u] Identification timed out (ADC=%u)\n", _index, adcValue);
            _state = SlotState::EMPTY;
        }
    }

    void _runSensorA() { int val = analogRead(_dataPin); /* SensorA logic */ }
    void _runSensorB() { /* SensorB logic */ }
    void _runSensorC() { /* SensorC logic */ }
    void _runSensorD() { /* SensorD logic */ }
};

//  HOTSWAP MANAGER

class HotswapManager {
public:
    HotswapManager() {
        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++)
            _slots[i] = new SensorSlot(i);
    }

    ~HotswapManager() {
        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++)
            delete _slots[i];
    }

    void begin() {
        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++)
            pinMode(Config::SLOT_ADC_PINS[i], INPUT);
        g_adcTimer = timerBegin(1000);
        timerAttachInterrupt(g_adcTimer, &onAdcTimer);
        timerAlarm(g_adcTimer, 1000, true, 0);
    }

    void update() {
        noInterrupts();
        uint8_t inserts = g_insertFlags; g_insertFlags = 0;
        uint8_t removes = g_removeFlags; g_removeFlags = 0;
        uint16_t adcSnap[Config::SLOT_COUNT];
        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++)
            adcSnap[i] = g_adcSnapshot[i];
        interrupts();

        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++) {
            if ((inserts | removes) & (1u << i))
                _slots[i]->process(adcSnap[i]);
            _slots[i]->update();
        }
    }

    const SensorSlot& slot(uint8_t i) const { return *_slots[i]; }

private:
    SensorSlot* _slots[Config::SLOT_COUNT];
};

//  GPS MANAGER

class GPSManager {
public:
    GPSManager() : _wiringChecked(false) {}

    void begin() {
        _serial.begin(Config::GPS_BAUD, SERIAL_8N1,
                      Config::GPS_RX_PIN, Config::GPS_TX_PIN);
    }

    void update() {
        while (_serial.available())
            _gps.encode(_serial.read());
        _checkWiring();
    }

    bool   locationValid() const { return _gps.location.isValid(); }
    bool   altitudeValid() const { return _gps.altitude.isValid(); }
    double lat()                 { return _gps.location.lat();     }
    double lng()                 { return _gps.location.lng();     }
    double altitude()            { return _gps.altitude.meters();  }

private:
    HardwareSerial _serial{2};
    TinyGPSPlus    _gps;
    bool           _wiringChecked;

    void _checkWiring() {
        if (_wiringChecked) return;
        if (_gps.charsProcessed() < 10) {
            Serial.println("WARNING: No GPS data — check wiring");
        } else if (_gps.charsProcessed() > Config::GPS_MIN_CHARS && !_gps.location.isValid()) {
            Serial.println("WARNING: GPS data flowing but no fix — check antenna/sky view");
            _wiringChecked = true;
        } else if (_gps.location.isValid()) {
            _wiringChecked = true;
        }
    }
};

//  IR SENSOR

class IRSensor {
public:
    void begin() { pinMode(Config::IR_PIN, INPUT); }

    int read() const {
        long sum = 0;
        for (int i = 0; i < Config::IR_SAMPLES; i++)
            sum += analogRead(Config::IR_PIN);
        return (int)(sum / Config::IR_SAMPLES);
    }
};

//  TEMP SENSOR (DHT11)

class TempSensor {
public:
    void begin() { _dht.begin(); }

    void update() {
        if (millis() - _lastRead < 1000) return;
        _lastRead    = millis();
        _temperature = _dht.readTemperature();
        _humidity    = _dht.readHumidity();
        _valid       = !(isnan(_temperature) || isnan(_humidity));
    }

    float temperature() const { return _temperature; }
    float humidity()    const { return _humidity;    }
    bool  valid()       const { return _valid;       }

private:
    DHT      _dht{Config::TEMP_PIN, DHT11};
    uint32_t _lastRead    = 0;
    float    _temperature = NAN;
    float    _humidity    = NAN;
    bool     _valid       = false;
};

//  GIMBAL CONTROLLER

class GimbalController {
public:
    GimbalController() : _posX(Config::SERVO_HOME), _posY(Config::SERVO_HOME), _idx(0) {
        memset(_buffer, 0, sizeof(_buffer));
    }

    void begin() {
        _servoX.attach(Config::SERVO_X_PIN);
        _servoY.attach(Config::SERVO_Y_PIN);
        _write();
    }

    void handleCommand(char cmd) {
        switch (cmd) {
            case 'w': _posY = _clamp(_posY + Config::SERVO_STEP); break;
            case 's': _posY = _clamp(_posY - Config::SERVO_STEP); break;
            case 'a': _posX = _clamp(_posX - Config::SERVO_STEP); break;
            case 'd': _posX = _clamp(_posX + Config::SERVO_STEP); break;
            default:  return;
        }
        _write();
    }

    void update() {
        while (Serial.available()) {
            char c = Serial.read();
            if (c == '\n') {
                _buffer[_idx] = '\0';
                _handleLine();
                _idx = 0;
            } else if (c != '\r') {
                if (_idx < Config::CMD_BUFFER_SIZE - 1)
                    _buffer[_idx++] = c;
                else
                    _idx = 0;
            }
        }
    }

    uint8_t posX() const { return _posX; }
    uint8_t posY() const { return _posY; }

private:
    Servo   _servoX;
    Servo   _servoY;
    uint8_t _posX;
    uint8_t _posY;
    char    _buffer[Config::CMD_BUFFER_SIZE];
    uint8_t _idx;

    void _handleLine() {
        if (_idx == 1) {
            char cmd = _buffer[0];
            if (cmd == 'w' || cmd == 'a' || cmd == 's' || cmd == 'd')
                handleCommand(cmd);
        }
    }

    void _write() {
        _servoX.write(_posX);
        _servoY.write(_posY);
    }

    uint8_t _clamp(int val) const {
        return (uint8_t)constrain(val, Config::SERVO_MIN, Config::SERVO_MAX);
    }
};

//  TELEMETRY PUBLISHER

class TelemetryPublisher {
public:
    TelemetryPublisher(GPSManager& gps, IRSensor& ir, TempSensor& temp,
                       GimbalController& gimbal, HotswapManager& hotswap)
        : _gps(gps), _ir(ir), _temp(temp), _gimbal(gimbal),
          _hotswap(hotswap), _lastPublish(0) {}

    void update() {
        if (millis() - _lastPublish < Config::TELEMETRY_INTERVAL_MS) return;
        _lastPublish += Config::TELEMETRY_INTERVAL_MS;
        _publish();
    }

private:
    GPSManager&       _gps;
    IRSensor&         _ir;
    TempSensor&       _temp;
    GimbalController& _gimbal;
    HotswapManager&   _hotswap;
    uint32_t          _lastPublish;

    void _publish() {
        StaticJsonDocument<512> doc;

        doc["type"] = "telemetry";
        doc["ir"]   = _ir.read();

        doc["lat"] = _gps.locationValid() ? _gps.lat() : (double)0;
        doc["lng"] = _gps.locationValid() ? _gps.lng() : (double)0;
        doc["alt"] = _gps.altitudeValid() ? _gps.altitude() : (double)0;

        if (_temp.valid()) {
            doc["temp"]     = _temp.temperature();
            doc["humidity"] = _temp.humidity();
        } else {
            doc["temp"]     = nullptr;
            doc["humidity"] = nullptr;
        }

        doc["servo_x"] = _gimbal.posX();
        doc["servo_y"] = _gimbal.posY();

        JsonArray slots = doc.createNestedArray("slots");
        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++) {
            const SensorSlot& s = _hotswap.slot(i);
            JsonObject o = slots.createNestedObject();
            o["slot"]   = i;
            o["state"]  = static_cast<uint8_t>(s.state());
            o["sensor"] = s.state() == SlotState::ACTIVE ? sensorTypeName(s.type()) : nullptr;
        }

        serializeJson(doc, Serial);
        Serial.println();
    }
};

//  MAIN SYSTEM

class SMTPPSystem {
public:
    SMTPPSystem() : _telemetry(_gps, _ir, _temp, _gimbal, _hotswap) {}

    void begin() {
        Serial.begin(Config::BAUD_RATE);
        _gps.begin();
        _ir.begin();
        _temp.begin();
        _gimbal.begin();
        _hotswap.begin();
    }

    void update() {
        _gps.update();
        _temp.update();
        _gimbal.update();
        _hotswap.update();
        _telemetry.update();
    }

private:
    GPSManager         _gps;
    IRSensor           _ir;
    TempSensor         _temp;
    GimbalController   _gimbal;
    HotswapManager     _hotswap;
    TelemetryPublisher _telemetry;
};

//  ENTRY POINT

SMTPPSystem smtpp;

void setup() { smtpp.begin(); }
void loop()  { smtpp.update(); }