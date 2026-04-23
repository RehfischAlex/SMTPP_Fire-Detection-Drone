import time
import base64
import json
import logging
import threading
import serial
from paho.mqtt import client as mqtt_client
 
import config
 
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)
 
 
class MQTTCommsManager:
 
    def __init__(self, serial_port: str = None):
        self._serial_port = serial_port or config.SERIAL_PORT
        self.ser: serial.Serial = None
        self._capture_callback = None
        self._sensor_callback  = None
        self._client = mqtt_client.Client(mqtt_client.CallbackAPIVersion.VERSION2)
        self._client.on_connect    = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message    = self._on_message
        self._stop_serial = threading.Event()
 
    #  Connection
 
    def connect(self):
        self._client.connect(config.BROKER, config.PORT)
        self._client.loop_start()
 
    def disconnect(self):
        self._stop_serial.set()
        self._client.disconnect()
        self._client.loop_stop()
 
    def connect_serial(self):
        try:
            self.ser = serial.Serial(self._serial_port, config.BAUD_RATE, timeout=1)
            logger.info(f"Connected to ESP32 on {self._serial_port}")
        except serial.SerialException as e:
            logger.warning(f"Serial connection failed: {e}")
 
    def start_serial_reader(self):
        def _read():
            while not self._stop_serial.is_set():
                try:
                    if self.ser and self.ser.in_waiting:
                        line = self.ser.readline().decode('utf-8').strip()
                        if line.startswith('{'):
                            self.publish_sensors(line)
                            if self._sensor_callback:
                                self._sensor_callback(json.loads(line))
                except Exception as e:
                    logger.warning(f"Serial read error: {e}")
                    time.sleep(1)
        t = threading.Thread(target=_read, daemon=True)
        t.start()
 
    def set_capture_callback(self, fn):
        self._capture_callback = fn
 
    def set_sensor_callback(self, fn):
        self._sensor_callback = fn
 
    #  MQTT Callbacks
 
    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code == 0:
            logger.info("Connected to MQTT broker")
            client.subscribe(config.TOPIC_GIMBAL)
            client.subscribe(config.TOPIC_CAPTURE)
            logger.info(f"Subscribed to {config.TOPIC_GIMBAL} and {config.TOPIC_CAPTURE}")
        else:
            logger.error(f"Failed to connect, code {reason_code}")
 
    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        logger.warning(f"Disconnected: {reason_code}")
        reconnect_count, reconnect_delay = 0, config.FIRST_RECONNECT_DELAY
        while reconnect_count < config.MAX_RECONNECT_COUNT:
            time.sleep(reconnect_delay)
            try:
                client.reconnect()
                logger.info("Reconnected to MQTT broker")
                return
            except Exception as e:
                logger.error(f"Reconnect attempt {reconnect_count + 1} failed: {e}")
            reconnect_delay = min(reconnect_delay * config.RECONNECT_RATE, config.MAX_RECONNECT_DELAY)
            reconnect_count += 1
        logger.error("Max reconnect attempts reached, giving up")
 
    def _on_message(self, client, userdata, msg):
        if msg.topic == config.TOPIC_GIMBAL and self.ser:
            cmd = msg.payload.decode()
            self.ser.write(cmd.encode())
            logger.info(f"Gimbal command forwarded: {cmd}")
        elif msg.topic == config.TOPIC_CAPTURE:
            logger.info("Capture trigger received")
            if self._capture_callback:
                self._capture_callback()
 
    #  Publishing Methods
 
    def publish_sensors(self, sensor_data: str):
        result = self._client.publish(config.TOPIC_SENSORS, sensor_data)
        if result[0] == 0:
            logger.info("Sensors published")
        else:
            logger.error("Sensor publish failed")
 
    def publish_image(self, image_path: str):
        with open(image_path, "rb") as f:
            encoded = base64.b64encode(f.read()).decode()
        result = self._client.publish(config.TOPIC_IMAGE, encoded)
        if result[0] == 0:
            logger.info("Image published")
        else:
            logger.error("Image publish failed")
 
    def publish_alert(self, status: str, confidence: float, sensor_data: dict):
        payload = json.dumps({
            "status":      status,
            "confidence":  confidence,
            "timestamp":   int(time.time()),
            "sensor_data": sensor_data,
        })
        result = self._client.publish(config.TOPIC_ALERT, payload)
        if result[0] == 0:
            logger.info(f"Alert published: {status}")
        else:
            logger.error("Alert publish failed")
 
    def send_gimbal(self, cmd: str):
        self._client.publish(config.TOPIC_GIMBAL, cmd)
        logger.info(f"Gimbal command sent: {cmd}")
 
    #  Main Loop
 
    def run(self):
        self.connect_serial()
        self.start_serial_reader()
        self.connect()
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            logger.info("Shutting down MQTTCommsManager")
        finally:
            self.disconnect()
            if self.ser:
                self.ser.close()
 
 
if __name__ == "__main__":
    manager = MQTTCommsManager()
    manager.run()