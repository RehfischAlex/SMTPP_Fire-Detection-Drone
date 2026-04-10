g#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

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

    // Servos
    constexpr uint8_t  SERVO_X_PIN   = 18;
    constexpr uint8_t  SERVO_Y_PIN   = 19;
    constexpr uint8_t  SERVO_MIN     = 0;
    constexpr uint8_t  SERVO_MAX     = 180;
    constexpr uint8_t  SERVO_HOME    = 90;
    constexpr uint8_t  SERVO_STEP    = 5;

    // Telemetry
    constexpr uint16_t TELEMETRY_INTERVAL_MS = 1000;
}

//  GPS MANAGER

class GPSManager {
public:
    GPSManager() : _wiringChecked(false), _lastWiringWarn(0) {}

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
    double lat()         { return _gps.location.lat();     }
    double lng()         { return _gps.location.lng();     }
    double altitude()    { return _gps.altitude.meters();  }

private:
    HardwareSerial _serial{2};
    TinyGPSPlus    _gps;
    bool           _wiringChecked;
    uint32_t       _lastWiringWarn;

    void _checkWiring() {
        if (_wiringChecked) return;
        uint32_t now = millis();
        if (now - _lastWiringWarn < 5000) return;
        _lastWiringWarn = now;
        if (_gps.charsProcessed() < 10) {
            Serial.println("WARNING: No GPS data — check wiring");
        } else {
            _wiringChecked = true;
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
    TelemetryPublisher(GPSManager& gps, IRSensor& ir, GimbalController& gimbal)
        : _gps(gps), _ir(ir), _gimbal(gimbal), _lastPublish(0) {}

    void update() {
        if (millis() - _lastPublish < Config::TELEMETRY_INTERVAL_MS) return;
        _lastPublish = millis();
        _publish();
    }

private:
    GPSManager&       _gps;
    IRSensor&         _ir;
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
        : _telemetry(_gps, _ir, _gimbal) {}

    void begin() {
        Serial.begin(Config::BAUD_RATE);
        _gps.begin();
        _ir.begin();
        _gimbal.begin();
    }

    void update() {
        _gps.update();
        _gimbal.update();
        _telemetry.update();
    }

private:
    GPSManager        _gps;
    IRSensor          _ir;
    GimbalController  _gimbal;
    TelemetryPublisher _telemetry;
};

//  ENTRY POINT

SMTPPSystem smtppSystem;

void setup() {
    smtppSystem.begin();
}

void loop() {
    smtppSystem.update();
}
