#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <DHT.h>

//  CONFIG

namespace Config {
    // Serial
    constexpr uint32_t BAUD_RATE     = 115200;

    // GPS
    constexpr uint32_t GPS_BAUD      = 9600;
    constexpr uint8_t  GPS_RX_PIN    = 16;
    constexpr uint8_t  GPS_TX_PIN    = 17;

    // IR
    constexpr uint8_t  IR_PIN        = 34;

    // Temp (DHT11)
    constexpr uint8_t  TEMP_PIN      = 4;

    // Servos
    constexpr uint8_t  SERVO_X_PIN   = 18;
    constexpr uint8_t  SERVO_Y_PIN   = 19;
    constexpr uint8_t  SERVO_MIN     = 0;
    constexpr uint8_t  SERVO_MAX     = 180;
    constexpr uint8_t  SERVO_HOME    = 90;
    constexpr uint8_t  SERVO_STEP    = 5;

    // Telemetry
    constexpr uint16_t TELEMETRY_INTERVAL_MS = 1500;
}

//  GPS MANAGER

class GPSManager {
public:
    GPSManager() : _wiringChecked(false) {}

    void begin() {
        _serial.begin(Config::GPS_BAUD, SERIAL_8N1,
                      Config::GPS_RX_PIN, Config::GPS_TX_PIN);
    }

    void update() {
        while (_serial.available()) {
            _gps.encode(_serial.read());
        }
        _checkWiring();
    }

    bool locationValid() const { return _gps.location.isValid(); }
    bool altitudeValid() const { return _gps.altitude.isValid(); }
    double lat()         const { return _gps.location.lat();     }
    double lng()         const { return _gps.location.lng();     }
    double altitude()    const { return _gps.altitude.meters();  }

private:
    HardwareSerial _serial{2};
    TinyGPSPlus    _gps;
    bool           _wiringChecked;

    void _checkWiring() {
        if (!_wiringChecked) {
            if (_gps.charsProcessed() < 10) {
                Serial.println("WARNING: No GPS data — check wiring");
            } else {
                _wiringChecked = true;
            }
        }
    }
};

//  IR SENSOR

class IRSensor {
public:
    void begin() {
        pinMode(Config::IR_PIN, INPUT);
    }

    int read() const {
        return analogRead(Config::IR_PIN);
    }
};

//  TEMP SENSOR (DHT11)

class TempSensor {
public:
    void begin() {
        _dht.begin();
    }

    void update() {
        if (millis() - _lastRead < 1000) return;

        _lastRead = millis();

        _temperature = _dht.readTemperature();
        _humidity    = _dht.readHumidity();
        _valid       = !(isnan(_temperature) || isnan(_humidity));
    }

    float temperature() const { return _temperature; }
    float humidity() const    { return _humidity; }
    bool valid() const        { return _valid; }

private:
    DHT _dht{Config::TEMP_PIN, DHT11};

    uint32_t _lastRead = 0;
    float _temperature = NAN;
    float _humidity    = NAN;
    bool  _valid       = false;
};

//  GIMBAL CONTROLLER

class GimbalController {
public:
    GimbalController() : _posX(Config::SERVO_HOME), _posY(Config::SERVO_HOME) {}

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
        if (Serial.available()) {
            handleCommand(Serial.read());
        }
    }

    uint8_t posX() const { return _posX; }
    uint8_t posY() const { return _posY; }

private:
    Servo   _servoX;
    Servo   _servoY;
    uint8_t _posX;
    uint8_t _posY;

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
    TelemetryPublisher(GPSManager& gps, IRSensor& ir, TempSensor& temp, GimbalController& gimbal)
        : _gps(gps), _ir(ir), _temp(temp), _gimbal(gimbal), _lastPublish(0) {}

    void update() {
        if (millis() - _lastPublish < Config::TELEMETRY_INTERVAL_MS) return;
        _lastPublish = millis();
        _publish();
    }

private:
    GPSManager&       _gps;
    IRSensor&         _ir;
    TempSensor&       _temp;
    GimbalController& _gimbal;
    uint32_t          _lastPublish;

    void _publish() {
        StaticJsonDocument<256> doc;

        doc["ir"] = _ir.read();

        if (_gps.locationValid()) {
            doc["lat"] = _gps.lat();
            doc["lng"] = _gps.lng();
        } else {
            doc["lat"] = nullptr;
            doc["lng"] = nullptr;
        }

        if (_gps.altitudeValid()) {
            doc["alt"] = _gps.altitude();
        } else {
            doc["alt"] = nullptr;
        }

        if (_temp.valid()) {
            doc["temp"] = _temp.temperature();
            doc["humidity"] = _temp.humidity();
        } else {
            doc["temp"] = nullptr;
            doc["humidity"] = nullptr;
        }

        doc["servo_x"] = _gimbal.posX();
        doc["servo_y"] = _gimbal.posY();

        serializeJson(doc, Serial);
        Serial.println();
    }
};

//  MAIN SYSTEM

class SMTPPSystem {
public:
    SMTPPSystem()
        : _telemetry(_gps, _ir, _temp, _gimbal) {}

    void begin() {
        Serial.begin(Config::BAUD_RATE);
        _gps.begin();
        _ir.begin();
        _temp.begin();
        _gimbal.begin();
    }

    void update() {
        _gps.update();
        _temp.update();
        _gimbal.update();
        _telemetry.update();
    }

private:
    GPSManager         _gps;
    IRSensor           _ir;
    TempSensor         _temp;
    GimbalController   _gimbal;
    TelemetryPublisher _telemetry;
};

//  ENTRY POINT

SMTPPSystem system;

void setup() {
    system.begin();
}

void loop() {
    system.update();
}