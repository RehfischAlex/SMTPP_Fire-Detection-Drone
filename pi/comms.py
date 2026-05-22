# comms.py

import time
import base64
import json
import logging
import os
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
        self._serial_lock = threading.Lock()

        self._client.reconnect_delay_set(
            min_delay=config.FIRST_RECONNECT_DELAY,
            max_delay=config.MAX_RECONNECT_DELAY
        )
        self._client.max_inflight_messages_set(10)

    #  Connection

    def connect(self):
        self._client.connect(config.BROKER, config.PORT)
        self._client.loop_start()

    def disconnect(self):
        self._stop_serial.set()
        self._client.loop_stop()
        self._client.disconnect()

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
                        line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                        if line.startswith('{'):
                            try:
                                data = json.loads(line)
                            except json.JSONDecodeError:
                                logger.warning(f"Bad serial JSON, skipping: {line}")
                                continue
                            self.publish_sensors(line)
                            if self._sensor_callback:
                                self._sensor_callback(data)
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
            client.subscribe(config.TOPIC_GIMBAL, qos=0)
            client.subscribe(config.TOPIC_CAPTURE, qos=1)
            logger.info(f"Subscribed to {config.TOPIC_GIMBAL} and {config.TOPIC_CAPTURE}")
        else:
            logger.error(f"Failed to connect, code {reason_code}")

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        logger.warning(f"Disconnected: {reason_code} — paho will retry")

    def _on_message(self, client, userdata, msg):
        if msg.topic == config.TOPIC_GIMBAL and self.ser and self.ser.is_open:
            cmd = msg.payload.decode(errors='ignore')
            with self._serial_lock:
                self.ser.write(f"{cmd}\n".encode())
            logger.info(f"Gimbal command forwarded: {cmd}")
        elif msg.topic == config.TOPIC_CAPTURE:
            logger.info("Capture trigger received")
            if self._capture_callback:
                self._capture_callback()

    #  Publishing Methods

    def publish_sensors(self, sensor_data: str):
        info = self._client.publish(config.TOPIC_SENSORS, sensor_data, qos=0)
        if info.rc != mqtt_client.MQTT_ERR_SUCCESS:
            logger.error("Sensor queuing failed")
        else:
            logger.info("Sensors queued")  # QoS 0 — no delivery confirmation

    def publish_image(self, image_path: str):
        if os.path.getsize(image_path) > 3_000_000:
            logger.warning(f"Image too large to publish, skipping: {image_path}")
            return
        with open(image_path, "rb") as f:
            encoded = base64.b64encode(f.read()).decode()
        info = self._client.publish(config.TOPIC_IMAGE, encoded, qos=1)
        if not info.wait_for_publish(timeout=2.0):
            logger.warning("Image publish timed out — broker may be slow")
        elif info.rc != mqtt_client.MQTT_ERR_SUCCESS:
            logger.error("Image publish failed")
        else:
            logger.info("Image published")

    def publish_alert(self, status: str, confidence: float, sensor_data: dict):
        payload = json.dumps({
            "status":      status,
            "confidence":  confidence,
            "timestamp":   int(time.time()),
            "sensor_data": sensor_data,
        })
        info = self._client.publish(config.TOPIC_ALERT, payload, qos=1)
        if not info.wait_for_publish(timeout=2.0):
            logger.warning("Alert publish timed out — broker may be slow")
        elif info.rc != mqtt_client.MQTT_ERR_SUCCESS:
            logger.error("Alert publish failed")
        else:
            logger.info(f"Alert published: {status}")

    def publish_drone_status(self, drone_status: str):
        payload = json.dumps({
            "drone_status": drone_status,
        })
        info = self._client.publish(config.TOPIC_STATUS, payload, qos=1)
        if not info.wait_for_publish(timeout=2.0):
            logger.warning("Drone status publish timed out — broker may be slow")
        elif info.rc != mqtt_client.MQTT_ERR_SUCCESS:
            logger.error("Drone status publish failed")
        else:
            logger.info(f"Drone status published: {drone_status}")

    def send_gimbal(self, cmd: str):
        self._client.publish(config.TOPIC_GIMBAL, cmd, qos=0)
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