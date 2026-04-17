#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <DHT.h>

// CONFIG

namespace Config {
    constexpr uint32_t BAUD_RATE             = 115200;

    // GPS
    constexpr uint32_t GPS_BAUD              = 9600;
    constexpr uint8_t  GPS_RX_PIN            = 16;
    constexpr uint8_t  GPS_TX_PIN            = 17;

    // IR
    constexpr uint8_t  IR_PIN                = 33;

    // Temperature 
    constexpr uint8_t  TEMP_PIN              = 4;

    // Servos
    constexpr uint8_t  SERVO_X_PIN           = 18;
    constexpr uint8_t  SERVO_Y_PIN           = 19;
    constexpr uint8_t  SERVO_HOME            = 60;
    constexpr uint8_t  SERVO_STEP            = 15;

    // Timing
    constexpr uint16_t TELEMETRY_INTERVAL_MS = 2000;
    constexpr uint16_t DHT_READ_INTERVAL_MS  = 3000; 
}

// GPS MANAGER

class GPSManager {
public:
    void begin() {
        _serial.begin(Config::GPS_BAUD, SERIAL_8N1,
                      Config::GPS_RX_PIN, Config::GPS_TX_PIN);
    }

    void update() {
        while (_serial.available()) {
            _gps.encode(_serial.read());
        }
    }

    bool   locationValid() { return _gps.location.isValid(); }
    bool   altitudeValid() { return _gps.altitude.isValid(); }
    double lat()           { return _gps.location.lat();     }
    double lng()           { return _gps.location.lng();     }
    double altitude()      { return _gps.altitude.meters();  }

private:
    HardwareSerial _serial{2};
    TinyGPSPlus    _gps;
};

// IR SENSOR

class IRSensor {
public:
    void begin() { pinMode(Config::IR_PIN, INPUT); }
    int  read()  { return analogRead(Config::IR_PIN); }
};

// TEMPERATURE SENSOR

class TempSensor {
public:
    void begin() {
        _dht.begin();
        _lastRead = millis();
    }

    void update() {
        if (millis() - _lastRead < Config::DHT_READ_INTERVAL_MS) return;

        _lastRead = millis();
        _temp     = _dht.readTemperature();
        _hum      = _dht.readHumidity();
        _valid    = !(isnan(_temp) || isnan(_hum));
    }

    float temperature() const { return _temp;  }
    float humidity()    const { return _hum;   }
    bool  valid()       const { return _valid; }

private:
    DHT      _dht{Config::TEMP_PIN, DHT11};
    uint32_t _lastRead = 0;
    float    _temp     = NAN;
    float    _hum      = NAN;
    bool     _valid    = false;
};

// GIMBAL CONTROLLER

class GimbalController {
public:
    void begin() {
        _servoX.attach(Config::SERVO_X_PIN);
        _servoY.attach(Config::SERVO_Y_PIN);
        delay(500);
        _servoX.write(Config::SERVO_HOME);
        delay(500);
        _servoY.write(Config::SERVO_HOME);
        delay(300);
    }

    void update() {
        if (!Serial.available()) return;

        char c = Serial.read();

        if (c == 'w') _y += Config::SERVO_STEP;
        if (c == 's') _y -= Config::SERVO_STEP;
        if (c == 'a') _x -= Config::SERVO_STEP;
        if (c == 'd') _x += Config::SERVO_STEP;

        _x = constrain(_x, 10, 110);
        _y = constrain(_y, 10, 110);

        _servoX.write(_x);
        _servoY.write(_y);
    }

    int x() const { return _x; }
    int y() const { return _y; }

private:
    Servo _servoX, _servoY;
    int   _x = Config::SERVO_HOME;
    int   _y = Config::SERVO_HOME;
};

// TELEMETRY PUBLISHER

class TelemetryPublisher {
public:
    TelemetryPublisher(GPSManager& gps, IRSensor& ir,
                       TempSensor& temp, GimbalController& gimbal)
        : _gps(gps), _ir(ir), _temp(temp), _gimbal(gimbal) {}

    void update() {
        if (millis() - _last < Config::TELEMETRY_INTERVAL_MS) return;
        _last = millis();
        publish();
    }

private:
    GPSManager&      _gps;
    IRSensor&        _ir;
    TempSensor&      _temp;
    GimbalController& _gimbal;
    uint32_t         _last = 0;

    void publish() {
        StaticJsonDocument<512> doc;

        doc["ir"] = _ir.read();

        if (_gps.locationValid()) {
            doc["lat"] = _gps.lat();
            doc["lng"] = _gps.lng();
        }

        if (_gps.altitudeValid()) {
            doc["alt"] = _gps.altitude();
        }

        if (_temp.valid()) {
            doc["temp"] = _temp.temperature();
            doc["hum"]  = _temp.humidity();
        }

        doc["servo_x"] = _gimbal.x();
        doc["servo_y"] = _gimbal.y();

        serializeJson(doc, Serial);
        Serial.println();
    }
};

// SYSTEM

class SMTPPSystem {
public:
    SMTPPSystem() : _telemetry(_gps, _ir, _temp, _gimbal) {}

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
    GPSManager       _gps;
    IRSensor         _ir;
    TempSensor       _temp;
    GimbalController _gimbal;
    TelemetryPublisher _telemetry;
};

// ENTRY

SMTPPSystem smtpp;

void setup() { smtpp.begin(); }
void loop()  { smtpp.update(); }
