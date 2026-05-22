import json
import logging
import time
import paho.mqtt.client as mqtt_client
import base64
import os
import uuid

import backend_config

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


class BackendCommsManager:

    def __init__(self):
        self._client = mqtt_client.Client(mqtt_client.CallbackAPIVersion.VERSION2)
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message = self._on_message

        self._client.reconnect_delay_set(
            min_delay=backend_config.FIRST_RECONNECT_DELAY,
            max_delay=backend_config.MAX_RECONNECT_DELAY
        )

        self._image_save_dir = backend_config.IMAGE_SAVE_DIR
        os.makedirs(self._image_save_dir, exist_ok=True)

    #  Connection

    def connect(self):
        self._client.connect(backend_config.BROKER, backend_config.PORT)
        self._client.loop_start()

    def disconnect(self):
        self._client.loop_stop()
        self._client.disconnect()

    #  MQTT Callbacks

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code == 0:
            logger.info("Connected to broker")
            client.subscribe(backend_config.TOPIC_ALERT,   qos=1)
            client.subscribe(backend_config.TOPIC_IMAGE,   qos=1)
            client.subscribe(backend_config.TOPIC_SENSORS, qos=0)
            client.subscribe(backend_config.TOPIC_STATUS,  qos=1)
            logger.info("Subscribed to alert, image, sensor, and status topics")
        else:
            logger.error(f"Failed to connect, code {reason_code}")

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        logger.warning(f"Disconnected: {reason_code} — paho will retry")

    def _on_message(self, client, userdata, msg):
        topic = msg.topic
        payload = msg.payload.decode(errors='ignore')

        if topic == backend_config.TOPIC_ALERT:
            self._handle_alert(payload)
        elif topic == backend_config.TOPIC_IMAGE:
            self._handle_image(payload)
        elif topic == backend_config.TOPIC_SENSORS:
            self._handle_sensors(payload)
        elif topic == backend_config.TOPIC_STATUS:
            self._handle_status(payload)
        else:
            logger.warning(f"Unhandled topic: {topic}")

    #  Message Handlers

    def _handle_alert(self, payload: str):
        try:
            data = json.loads(payload)
            required = ("status", "confidence", "timestamp")
            if not all(k in data for k in required):
                logger.warning(f"Malformed alert payload: {data}")
                return
            logger.info(f"Alert received — status: {data['status']}, "
                        f"confidence: {data['confidence']}, "
                        f"timestamp: {data['timestamp']}")
        except json.JSONDecodeError:
            logger.warning(f"Bad alert JSON: {payload}")

    def _handle_image(self, payload: str):
        if len(payload) > 5_000_000:
            logger.warning("Image payload too large, dropping")
            return
        try:
            decoded = base64.b64decode(payload, validate=True)
            filename = os.path.join(self._image_save_dir, f"fire_{uuid.uuid4().hex}.jpg")
            with open(filename, "wb") as f:
                f.write(decoded)
            logger.info(f"Image saved to {filename}")
        except Exception as e:
            logger.error(f"Image decode fail: {e}")

    def _handle_sensors(self, payload: str):
        try:
            data = json.loads(payload)
            logger.info(f"Sensor data received: {data}")
        except json.JSONDecodeError:
            logger.warning(f"Bad sensor JSON: {payload}")

    def _handle_status(self, payload: str):
        try:
            data = json.loads(payload)
            status = data.get("drone_status", "UNKNOWN")
            if status == "ONLINE":
                logger.info(f"Drone status: ONLINE")
            elif status == "RECOVERED":
                logger.info(f"Drone status: RECOVERED")
            elif status in ("CAMERA_FAULT", "INFERENCE_FAULT", "WATCHDOG_TIMEOUT", "UNKNOWN"):
                logger.error(f"Drone status: FAULT — {status}")
            else:
                logger.warning(f"Drone status: {status}")
        except json.JSONDecodeError:
            logger.warning(f"Bad status JSON: {payload}")

    #  Publishing

    def send_gimbal(self, cmd: str):
        self._client.publish(backend_config.TOPIC_GIMBAL, cmd + "\n", qos=0)
        logger.info(f"Gimbal command sent: {cmd}")

    def send_capture(self):
        self._client.publish(backend_config.TOPIC_CAPTURE, "capture", qos=1)
        logger.info("Capture trigger sent")

    def clear_images(self):
        for f in os.listdir(self._image_save_dir):
            if f.startswith("fire_") and f.endswith(".jpg"):
                fp = os.path.join(self._image_save_dir, f)
                if os.path.isfile(fp):
                    os.remove(fp)
        logger.info("Image folder cleared")

    #  Main Loop

    def run(self):
        self.clear_images()
        self.connect()
        print("Gimbal controls: w/a/s/d + Enter. P to capture. Q to quit.")
        try:
            while True:
                cmd = input().strip().lower()
                if cmd == 'q':
                    break
                elif cmd in ('w', 'a', 's', 'd'):
                    self.send_gimbal(cmd)
                elif cmd == 'p':
                    self.send_capture()
                else:
                    print("Invalid command. Use w/a/s/d for gimbal, p to capture.")
        except KeyboardInterrupt:
            logger.info("Shutting down BackendCommsManager")
        finally:
            self.disconnect()


if __name__ == "__main__":
    backend = BackendCommsManager()
    backend.run()