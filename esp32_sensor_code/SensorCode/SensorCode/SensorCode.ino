#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <new>

// CONFIG

namespace Config {

    constexpr uint32_t BAUD_RATE             = 115200;
    constexpr uint32_t RESET_ACK_DELAY_MS    = 100;

    // GPS
    constexpr uint32_t GPS_BAUD              = 9600;
    constexpr uint8_t  GPS_RX_PIN            = 16;
    constexpr uint8_t  GPS_TX_PIN            = 17;
    constexpr uint8_t  GPS_MIN_CHARS         = 50;
    constexpr uint32_t GPS_STALE_MS          = 10000; // treat fix as stale after 10s

    // Fixed IR sensor
    // moved off GPIO34 to avoid ADC conflict
    constexpr uint8_t  IR_PIN                = 27;
    constexpr uint8_t  IR_SAMPLES            = 5;

    // Gimbal
    constexpr uint8_t  SERVO_X_PIN           = 18;
    constexpr uint8_t  SERVO_Y_PIN           = 19;
    constexpr uint8_t  SERVO_MIN             = 0;
    constexpr uint8_t  SERVO_MAX             = 180;
    constexpr uint8_t  SERVO_HOME            = 90;
    constexpr uint8_t  SERVO_STEP            = 15;

    // Telemetry
    constexpr uint16_t TELEMETRY_INTERVAL_MS = 1500;

    // Command parser
    constexpr uint8_t  CMD_BUFFER_SIZE       = 64;

    // Watchdog
    constexpr uint32_t WDT_TIMEOUT_MS        = 5000;

    // Modular payload slots
    constexpr uint8_t  SLOT_COUNT                 = 4;
    constexpr uint8_t  SLOT_ADC_PINS[SLOT_COUNT]  = {36, 39, 34, 35};
    constexpr uint8_t  SLOT_DATA_PINS[SLOT_COUNT] = {32, 33, 25, 26};
    constexpr uint32_t SLOT_ADC_SETTLE_MS         = 10;

    // Sensor identification ADC bands
    constexpr uint16_t TEMP_DHT11_MIN    = 150;
    constexpr uint16_t TEMP_DHT11_MAX    = 287;

    constexpr uint16_t TEMP_DHT22_MIN    = 416;
    constexpr uint16_t TEMP_DHT22_MAX    = 616;

    constexpr uint16_t TEMP_DS18B20_MIN  = 1707;
    constexpr uint16_t TEMP_DS18B20_MAX  = 1907;

    constexpr uint16_t FLAME_MIN         = 2425;
    constexpr uint16_t FLAME_MAX         = 2625;

    constexpr uint16_t IR_MODULE_MIN     = 3552;
    constexpr uint16_t IR_MODULE_MAX     = 3752;

    constexpr uint16_t SENSOR6_MIN       = 3866;
    constexpr uint16_t SENSOR6_MAX       = 4095;

    constexpr uint16_t SLOT_EMPTY_THRESHOLD = 100;
}

// STATUS

enum class Status : uint8_t {
    OK = 0,
    ERR_NOT_INITIALISED,
    ERR_HARDWARE_FAULT,
    ERR_INVALID_ARG,
    ERR_TIMEOUT,
};

static const char* statusName(Status s) {
    switch (s) {
        case Status::OK:                  return "ok";
        case Status::ERR_NOT_INITIALISED: return "not_init";
        case Status::ERR_HARDWARE_FAULT:  return "hw_fault";
        case Status::ERR_INVALID_ARG:     return "bad_arg";
        case Status::ERR_TIMEOUT:         return "timeout";
        default:                          return "unknown";
    }
}

// HAL

namespace HAL {

    inline void pinMode(uint8_t pin, uint8_t mode) {
        ::pinMode(pin, mode);
    }

    inline int analogRead(uint8_t pin) {
        return ::analogRead(pin);
    }

    inline uint32_t millis() {
        return ::millis();
    }

    inline void delay(uint32_t ms) {
        ::delay(ms);
    }

    inline uint32_t freeHeap() {
        return ESP.getFreeHeap();
    }

    inline uint32_t minFreeHeap() {
        return ESP.getMinFreeHeap();
    }

    inline uint32_t maxAllocHeap() {
        return ESP.getMaxAllocHeap();
    }

    inline esp_reset_reason_t resetReason() {
        return esp_reset_reason();
    }

    inline void restart() {
        ESP.restart();
    }
}

// SENSOR MODULE INTERFACE

class ISensorModule {
public:

    virtual Status begin(uint8_t dataPin) = 0;
    virtual void update() = 0;
    virtual const char* name() = 0;
    virtual Status status() = 0;
    virtual float value() = 0;  // sensor reading — semantics depend on type

    virtual ~ISensorModule() {}

protected:

    bool _throttle(uint32_t intervalMs) {
        if (HAL::millis() - _lastRead < intervalMs)
            return false;

        _lastRead = HAL::millis();
        return true;
    }

    uint32_t _lastRead = 0;
};

// DHT BASE

class TempSensorDHT : public ISensorModule {
public:

    explicit TempSensorDHT(uint8_t type)
        : _type(type) {}

    virtual ~TempSensorDHT() override {
        delete _dht;
    }

    Status begin(uint8_t dataPin) override {

        _dht = new(std::nothrow) DHT(dataPin, _type);

        if (!_dht) {
            _status = Status::ERR_HARDWARE_FAULT;
            return _status;
        }

        _dht->begin();

        _status = Status::OK;
        return _status;
    }

    Status status() override {
        return _status;
    }

    float value() override {
        return _temperature;  // degrees C, NAN if invalid
    }

protected:

    void _read(uint32_t intervalMs) {

        if (_status != Status::OK)
            return;

        if (!_throttle(intervalMs))
            return;

        _temperature = _dht->readTemperature();
        _humidity    = _dht->readHumidity();

        _valid = !(isnan(_temperature) || isnan(_humidity));

        _status = _valid
                    ? Status::OK
                    : Status::ERR_HARDWARE_FAULT;
    }

private:

    uint8_t _type;

    DHT* _dht = nullptr;

    float _temperature = NAN;
    float _humidity    = NAN;

    bool _valid = false;

    Status _status = Status::ERR_NOT_INITIALISED;
};

// DHT11

class TempSensorDHT11 : public TempSensorDHT {
public:

    TempSensorDHT11()
        : TempSensorDHT(DHT11) {}

    void update() override {
        _read(1000);
    }

    const char* name() override {
        return "DHT11";
    }
};

// DHT22

class TempSensorDHT22 : public TempSensorDHT {
public:

    TempSensorDHT22()
        : TempSensorDHT(DHT22) {}

    void update() override {
        _read(2000);
    }

    const char* name() override {
        return "DHT22";
    }
};

// DS18B20

class TempSensorDS18B20 : public ISensorModule {
public:

    ~TempSensorDS18B20() override {
        delete _dallas;
        delete _oneWire;
    }

    Status begin(uint8_t dataPin) override {

        _oneWire = new(std::nothrow) OneWire(dataPin);

        if (!_oneWire) {
            _status = Status::ERR_HARDWARE_FAULT;
            return _status;
        }

        _dallas = new(std::nothrow) DallasTemperature(_oneWire);

        if (!_dallas) {
            delete _oneWire;
            _oneWire = nullptr;

            _status = Status::ERR_HARDWARE_FAULT;
            return _status;
        }

        _dallas->begin();

        _status = Status::OK;
        return _status;
    }

    void update() override {

        if (_status != Status::OK)
            return;

        if (!_throttle(1000))
            return;

        _dallas->requestTemperatures();

        _temperature = _dallas->getTempCByIndex(0);

        _valid = _temperature != DEVICE_DISCONNECTED_C;

        _status = _valid
                    ? Status::OK
                    : Status::ERR_HARDWARE_FAULT;
    }

    const char* name() override {
        return "DS18B20";
    }

    Status status() override {
        return _status;
    }

    float value() override {
        return _temperature;  // degrees C, DEVICE_DISCONNECTED_C if invalid
    }

private:

    OneWire* _oneWire = nullptr;
    DallasTemperature* _dallas = nullptr;

    float _temperature = NAN;

    bool _valid = false;

    Status _status = Status::ERR_NOT_INITIALISED;
};

// FLAME SENSOR

class FlameSensor : public ISensorModule {
public:

    Status begin(uint8_t dataPin) override {

        _dataPin = dataPin;

        _status = Status::OK;

        return _status;
    }

    void update() override {

        if (_status != Status::OK)
            return;

        if (!_throttle(100))
            return;

        _raw = HAL::analogRead(_dataPin);

        _detected = _raw < 1000;
    }

    const char* name() override {
        return "FlameSensor";
    }

    Status status() override {
        return _status;
    }

    float value() override {
        return (float)_raw;  // raw ADC — lower = more flame
    }

private:

    uint8_t _dataPin = 0;

    int _raw = 0;

    bool _detected = false;

    Status _status = Status::ERR_NOT_INITIALISED;
};

// IR MODULE

class IRSensorModule : public ISensorModule {
public:

    Status begin(uint8_t dataPin) override {

        _dataPin = dataPin;

        _status = Status::OK;

        return _status;
    }

    void update() override {

        if (_status != Status::OK)
            return;

        if (!_throttle(50))
            return;

        long sum = 0;

        for (int i = 0; i < Config::IR_SAMPLES; i++)
            sum += HAL::analogRead(_dataPin);

        _value = (int)(sum / Config::IR_SAMPLES);
    }

    const char* name() override {
        return "IRModule";
    }

    Status status() override {
        return _status;
    }

    float value() override {
        return (float)_value;  // raw ADC
    }

private:

    uint8_t _dataPin = 0;

    int _value = 0;

    Status _status = Status::ERR_NOT_INITIALISED;
};

// SENSOR6 STUB

class Sensor6Module : public ISensorModule {
public:

    Status begin(uint8_t dataPin) override {

        _dataPin = dataPin;

        _status = Status::OK;

        return _status;
    }

    void update() override {}

    const char* name() override {
        return "Sensor6";
    }

    Status status() override {
        return _status;
    }

    float value() override {
        return 0.0f;  // stub — no data
    }

private:

    uint8_t _dataPin = 0;

    Status _status = Status::ERR_NOT_INITIALISED;
};

// SENSOR SLOT

class SensorSlot {
public:

    explicit SensorSlot(uint8_t index)
        : _index(index),
          _dataPin(Config::SLOT_DATA_PINS[index]) {}

    ~SensorSlot() {
        delete _module;
    }

    void identify(uint16_t adcValue) {

        if (adcValue < Config::SLOT_EMPTY_THRESHOLD) {
            Serial.printf("[Slot %u] Empty (ADC=%u)\n", _index, adcValue);
            return;
        }

        if      (adcValue >= Config::TEMP_DHT11_MIN   && adcValue <= Config::TEMP_DHT11_MAX)
            _module = new(std::nothrow) TempSensorDHT11();

        else if (adcValue >= Config::TEMP_DHT22_MIN   && adcValue <= Config::TEMP_DHT22_MAX)
            _module = new(std::nothrow) TempSensorDHT22();

        else if (adcValue >= Config::TEMP_DS18B20_MIN && adcValue <= Config::TEMP_DS18B20_MAX)
            _module = new(std::nothrow) TempSensorDS18B20();

        else if (adcValue >= Config::FLAME_MIN        && adcValue <= Config::FLAME_MAX)
            _module = new(std::nothrow) FlameSensor();

        else if (adcValue >= Config::IR_MODULE_MIN    && adcValue <= Config::IR_MODULE_MAX)
            _module = new(std::nothrow) IRSensorModule();

        else if (adcValue >= Config::SENSOR6_MIN      && adcValue <= Config::SENSOR6_MAX)
            _module = new(std::nothrow) Sensor6Module();

        if (!_module) {
            Serial.printf("[Slot %u] Allocation failed\n", _index);
            return;
        }

        Status s = _module->begin(_dataPin);

        if (s == Status::OK) {

            Serial.printf(
                "[Slot %u] Found: %s (ADC=%u)\n",
                _index,
                _module->name(),
                adcValue
            );

        } else {

            Serial.printf(
                "[Slot %u] Init failed: %s (ADC=%u) — %s\n",
                _index,
                _module->name(),
                adcValue,
                statusName(s)
            );

            delete _module;
            _module = nullptr;
        }
    }

    void update() {

        if (_module)
            _module->update();
    }

    bool active() const {
        return _module != nullptr;
    }

    const char* sensor() const {
        return _module ? _module->name() : nullptr;
    }

    Status moduleStatus() const {
        return _module
                ? _module->status()
                : Status::ERR_NOT_INITIALISED;
    }

    float moduleValue() const {
        return _module ? _module->value() : 0.0f;
    }

private:

    uint8_t _index;
    uint8_t _dataPin;

    ISensorModule* _module = nullptr;
};

// HOTSWAP MANAGER

class HotswapManager {
public:

    Status begin() {

        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++) {

            HAL::pinMode(Config::SLOT_ADC_PINS[i], INPUT);

            HAL::delay(Config::SLOT_ADC_SETTLE_MS);

            uint16_t adc =
                (uint16_t)HAL::analogRead(Config::SLOT_ADC_PINS[i]);

            _slots[i].identify(adc);
        }

        return Status::OK;
    }

    void update() {

        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++)
            _slots[i].update();
    }

    const SensorSlot& slot(uint8_t i) const {
        return _slots[i];
    }

private:

    SensorSlot _slots[Config::SLOT_COUNT] = {
        SensorSlot(0),
        SensorSlot(1),
        SensorSlot(2),
        SensorSlot(3)
    };
};

// GPS DRIVER

class GPSDriver {
public:

    GPSDriver()
        : _wiringChecked(false) {}

    Status begin() {

        _serial.begin(
            Config::GPS_BAUD,
            SERIAL_8N1,
            Config::GPS_RX_PIN,
            Config::GPS_TX_PIN
        );

        return Status::OK;
    }

    void update() {

        while (_serial.available())
            _gps.encode(_serial.read());

        _checkWiring();
    }

    bool locationValid() const {
        return _gps.location.isValid();
    }

    bool altitudeValid() const {
        return _gps.altitude.isValid();
    }

    bool locationFresh() const {
        return _gps.location.isValid() &&
               _gps.location.age() < Config::GPS_STALE_MS;
    }

    double lat() {
        return _gps.location.lat();
    }

    double lng() {
        return _gps.location.lng();
    }

    double altitude() {
        return _gps.altitude.meters();
    }

    uint32_t fixAgeMs() {
        return _gps.location.isValid() ? _gps.location.age() : 0xFFFFFFFF;
    }

private:

    HardwareSerial _serial{2};

    TinyGPSPlus _gps;

    bool _wiringChecked;

    uint32_t _lastWarning = 0;

    void _warn(const char* msg) {

        if (HAL::millis() - _lastWarning < 5000)
            return;

        _lastWarning = HAL::millis();

        Serial.println(msg);
    }

    void _checkWiring() {

        if (_wiringChecked)
            return;

        if (_gps.charsProcessed() < 10) {

            _warn("WARNING: No GPS data — check wiring");

        } else if (
            _gps.charsProcessed() > Config::GPS_MIN_CHARS &&
            !_gps.location.isValid()
        ) {

            _warn("WARNING: GPS data flowing but no fix — check antenna/sky");

        } else if (_gps.location.isValid()) {

            _wiringChecked = true;
        }
    }
};

// IR DRIVER

class IRDriver {
public:

    Status begin() {

        HAL::pinMode(Config::IR_PIN, INPUT);

        return Status::OK;
    }

    int read() const {

        long sum = 0;

        for (int i = 0; i < Config::IR_SAMPLES; i++)
            sum += HAL::analogRead(Config::IR_PIN);

        return (int)(sum / Config::IR_SAMPLES);
    }
};

// GIMBAL DRIVER

class GimbalDriver {
public:

    GimbalDriver()
        : _posX(Config::SERVO_HOME),
          _posY(Config::SERVO_HOME) {}

    Status begin() {

        _servoX.attach(Config::SERVO_X_PIN);
        _servoY.attach(Config::SERVO_Y_PIN);

        _write();

        return Status::OK;
    }

    Status handleCommand(char cmd) {

        switch (cmd) {

            case 'w':
                _posY = _clamp(_posY + Config::SERVO_STEP);
                break;

            case 's':
                _posY = _clamp(_posY - Config::SERVO_STEP);
                break;

            case 'a':
                _posX = _clamp(_posX - Config::SERVO_STEP);
                break;

            case 'd':
                _posX = _clamp(_posX + Config::SERVO_STEP);
                break;

            default:
                return Status::ERR_INVALID_ARG;
        }

        _write();

        return Status::OK;
    }

    uint8_t posX() const {
        return _posX;
    }

    uint8_t posY() const {
        return _posY;
    }

private:

    Servo _servoX;
    Servo _servoY;

    uint8_t _posX;
    uint8_t _posY;

    void _write() {

        _servoX.write(_posX);
        _servoY.write(_posY);
    }

    uint8_t _clamp(int val) const {

        return (uint8_t)constrain(
            val,
            Config::SERVO_MIN,
            Config::SERVO_MAX
        );
    }
};

// COMMAND HANDLER

class CommandHandler {
public:

    explicit CommandHandler(GimbalDriver& gimbal)
        : _gimbal(gimbal) {

        memset(_buffer, 0, sizeof(_buffer));
    }

    void update() {

        while (Serial.available()) {

            char c = Serial.read();

            // recover after overflow
            if (_overflowed) {

                if (c == '\n') {
                    _overflowed = false;
                    _idx = 0;
                }

                continue;
            }

            if (c == '\n') {

                _buffer[_idx] = '\0';

                _dispatch();

                _idx = 0;

            } else if (c != '\r') {

                if (_idx < Config::CMD_BUFFER_SIZE - 1) {

                    _buffer[_idx++] = c;

                } else {

                    _overflowed = true;

                    Serial.println("{\"type\":\"cmd_overflow\"}");
                }
            }
        }
    }

private:

    GimbalDriver& _gimbal;

    char _buffer[Config::CMD_BUFFER_SIZE];

    uint8_t _idx = 0;

    bool _overflowed = false;

    void _dispatch() {

        if (_idx == 0)
            return;

        if (_buffer[0] == '{') {

            StaticJsonDocument<64> doc;

            if (deserializeJson(doc, _buffer)
                != DeserializationError::Ok)
                return;

            const char* cmd = doc["cmd"];

            if (!cmd)
                return;

            if (strcmp(cmd, "reset") == 0) {

                Serial.println("{\"type\":\"reset_ack\"}");

                HAL::delay(Config::RESET_ACK_DELAY_MS);

                HAL::restart();
            }

            return;
        }

        if (_idx == 1)
            _gimbal.handleCommand(_buffer[0]);
    }
};

// TELEMETRY

class TelemetryPublisher {
public:

    TelemetryPublisher(
        GPSDriver& gps,
        IRDriver& ir,
        GimbalDriver& gimbal,
        HotswapManager& hotswap
    )
        : _gps(gps),
          _ir(ir),
          _gimbal(gimbal),
          _hotswap(hotswap) {}

    void update() {

        if (HAL::millis() - _lastPublish
            < Config::TELEMETRY_INTERVAL_MS)
            return;

        _lastPublish += Config::TELEMETRY_INTERVAL_MS;

        _publish();
    }

private:

    GPSDriver& _gps;
    IRDriver& _ir;
    GimbalDriver& _gimbal;
    HotswapManager& _hotswap;

    uint32_t _lastPublish = 0;

    void _publish() {

        StaticJsonDocument<1024> doc;

        doc["type"] = "telemetry";

        doc["ir"] = _ir.read();

        // GPS — publish coordinates only if fix is fresh
        bool fresh = _gps.locationFresh();

        doc["lat"]        = fresh ? _gps.lat()      : 0.0;
        doc["lng"]        = fresh ? _gps.lng()       : 0.0;
        doc["alt"]        = _gps.altitudeValid()     ? _gps.altitude() : 0.0;
        doc["gps_valid"]  = _gps.locationValid();
        doc["gps_fresh"]  = fresh;
        doc["gps_age_ms"] = _gps.fixAgeMs();

        doc["servo_x"] = _gimbal.posX();
        doc["servo_y"] = _gimbal.posY();

        uint32_t freeHeap = HAL::freeHeap();
        uint32_t maxAlloc = HAL::maxAllocHeap();

        doc["free_heap"] = freeHeap;
        doc["min_heap"]  = HAL::minFreeHeap();
        doc["max_alloc"] = maxAlloc;

        doc["heap_frag"] =
            (freeHeap > 0)
                ? (uint8_t)(
                    100 -
                    ((float)maxAlloc /
                    (float)freeHeap * 100.0f)
                )
                : 100;

        doc["reset_reason"] =
            (uint32_t)HAL::resetReason();

        JsonArray slots = doc.createNestedArray("slots");

        for (uint8_t i = 0; i < Config::SLOT_COUNT; i++) {

            const SensorSlot& s = _hotswap.slot(i);

            JsonObject o = slots.createNestedObject();

            o["slot"]   = i;
            o["active"] = s.active();
            o["sensor"] = s.sensor();
            o["status"] = statusName(s.moduleStatus());
            o["value"]  = s.moduleValue();  // actual sensor reading
        }

        if (doc.overflowed()) {
            Serial.println("{\"type\":\"json_overflow\"}");
            return;
        }

        serializeJson(doc, Serial);

        Serial.println();
    }
};

// MAIN SYSTEM

class SMTPPSystem {
public:

    SMTPPSystem()
        : _cmdHandler(_gimbal),
          _telemetry(
              _gps,
              _ir,
              _gimbal,
              _hotswap
          ) {}

    void begin() {

        Serial.begin(Config::BAUD_RATE);

        esp_task_wdt_config_t wdt_config = {
            .timeout_ms     = Config::WDT_TIMEOUT_MS,
            .idle_core_mask = 0,
            .trigger_panic  = true
        };

        esp_task_wdt_init(&wdt_config);

        esp_task_wdt_add(NULL);

        _checkInit("GPS",     _gps.begin());
        _checkInit("IR",      _ir.begin());
        _checkInit("Gimbal",  _gimbal.begin());
        _checkInit("Hotswap", _hotswap.begin());
    }

    void update() {

        esp_task_wdt_reset();

        _gps.update();

        esp_task_wdt_reset();

        _cmdHandler.update();

        esp_task_wdt_reset();

        _hotswap.update();

        esp_task_wdt_reset();

        _telemetry.update();
    }

private:

    GPSDriver _gps;
    IRDriver _ir;
    GimbalDriver _gimbal;
    HotswapManager _hotswap;

    CommandHandler _cmdHandler;

    TelemetryPublisher _telemetry;

    static void _checkInit(
        const char* name,
        Status s
    ) {

        if (s != Status::OK) {

            Serial.printf(
                "[BOOT] %s init failed: %s\n",
                name,
                statusName(s)
            );

        } else {

            Serial.printf(
                "[BOOT] %s ok\n",
                name
            );
        }
    }
};

// ENTRY

SMTPPSystem smtpp;

void setup() {
    smtpp.begin();
}

void loop() {
    smtpp.update();
}
