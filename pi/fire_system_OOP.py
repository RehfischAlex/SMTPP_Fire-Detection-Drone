import cv2
import os
import time
import numpy as np
try:
    from picamera2 import Picamera2
except ImportError:
    Picamera2 = None
from ultralytics import YOLO
from comms import MQTTCommsManager
import logging
import threading
import config
import queue
from pydantic import BaseModel, ValidationError
 
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)
 
class SensorReading(BaseModel):
    ir:      float = 0.0
    temp:    float = 0.0
    lat:     float = 0.0
    lng:     float = 0.0
    servo_x: float = 0.0
    servo_y: float = 0.0
 
class FireDetectionSystem:
    def __init__(self):
        self.classify_model_path  = config.CLASSIFY_MODEL_PATH
        self.detection_model_path = config.DETECT_MODEL_PATH
        self.photo_save_dir       = config.PHOTO_SAVE_DIR
        self.current_photo_dir    = config.CURRENT_PHOTO_DIR
        self.photo_cooldown       = config.PHOTO_COOLDOWN
        self.detect_conf          = config.DETECT_CONF
        self.classify_conf        = config.CLASSIFY_CONF
        self.FRAMES_REQUIRED      = config.FRAMES_REQUIRED
        self._sensor_lock         = threading.Lock()
        self._capture_queue = queue.Queue()
 
        self.sensor_data          = {}
 
        self.comms = MQTTCommsManager()
        self.comms.connect()
        self.comms.connect_serial()
        self.comms.start_serial_reader()
        self.comms.set_capture_callback(self.capture_and_publish)
        self.comms.set_sensor_callback(self._update_sensors)
 
        os.makedirs(self.photo_save_dir, exist_ok=True)
        os.makedirs(self.current_photo_dir, exist_ok=True)
 
        self.cap = None
        if Picamera2 is None:
            logger.error("Picamera2 not installed — running without camera, YOLO disabled")
            self.classify_model = None
            self.detect_model   = None
        else:
            try:
                self.cap = Picamera2()
                self.cap.configure(
                    self.cap.create_preview_configuration(
                        main={"format": "RGB888", "size": (640, 480)}
                    )
                )
                self.cap.start()
                time.sleep(2)
                self.cap.set_controls({
                    "AwbEnable": True,
                    "AeEnable": True
                })
                self.classify_model = YOLO(self.classify_model_path)
                self.detect_model   = YOLO(self.detection_model_path)
            except Exception as e:
                logger.error(f"Camera init failed: {e} — running without camera, YOLO disabled")
                self.cap            = None
                self.classify_model = None
                self.detect_model   = None
 
        self.frame_streak       = 0
        self.prev_photo_taken   = 0
       
    def run_models(self, frame):
        cls_result = self.classify_model(frame, verbose=False)
        cls_label  = cls_result[0].names[cls_result[0].probs.top1]
        cls_conf   = cls_result[0].probs.top1conf.item()
 
        det_results = self.detect_model(frame, verbose=False)
        boxes_drawn = 0
        for box in det_results[0].boxes:
            det_conf = box.conf.item()
            if det_conf > self.detect_conf:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(frame, f"fire {det_conf:.0%}", (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                boxes_drawn += 1
 
        return cls_label, cls_conf, boxes_drawn
 
    def handle_detection(self, frame, cls_label, cls_conf, boxes_drawn):
        if cls_label == "fire" and cls_conf > self.classify_conf and boxes_drawn > 0:
            self.frame_streak += 1
        else:
            self.frame_streak = 0
 
        if self.frame_streak >= self.FRAMES_REQUIRED:
            if time.time() - self.prev_photo_taken > self.photo_cooldown:
                filename = os.path.join(self.photo_save_dir, f"fire_{int(time.time())}.jpg")
                cv2.imwrite(filename, frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                self.prev_photo_taken = time.time()
                logger.info(f"Fire image saved: {filename}")
                with self._sensor_lock:
                    data = dict(self.sensor_data)
                self.comms.publish_alert("FIRE_DETECTED", cls_conf, data)
                self.comms.publish_image(filename)
 
        elif cls_label == "fire" and cls_conf > self.classify_conf:
            logger.info(f"Possible fire — {cls_conf:.1%}")
 
    def capture_and_publish(self):
        self._capture_queue.put(True)
        logger.info("Capture requested via MQTT")
 
    def _update_sensors(self, data):
        try:
            reading = SensorReading(**data)
            with self._sensor_lock:
                self.sensor_data.update(reading.model_dump())
        except ValidationError as e:
            logger.error(f"Invalid sensor data received: {e}")
 
    def run(self):
        try:
            while True:
                if self.cap is not None:
                    try:
                        frame = self.cap.capture_array()
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    except Exception as e:
                        logger.error(f"Frame capture failed: {e}")
                        time.sleep(0.5)
                        continue
 
                    cls_label, cls_conf, boxes_drawn = self.run_models(frame)
                    self.handle_detection(frame, cls_label, cls_conf, boxes_drawn)
                else:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                    time.sleep(0.1)
 
                if not self._capture_queue.empty():
                    self._capture_queue.get()
                    if self.cap is not None:
                        filename = os.path.join(self.current_photo_dir, f"capture_{int(time.time())}.jpg")
                        cv2.imwrite(filename, frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                        self.comms.publish_image(filename)
                        logger.info(f"Manual capture saved and published: {filename}")
                    else:
                        logger.warning("Capture requested but no camera available")
                time.sleep(0.1)
 
        except KeyboardInterrupt:
            logger.info("Shutting down")
        finally:
            if self.cap is not None:
                self.cap.stop()
                logger.info("Camera released")
 
if __name__ == "__main__":
    system = FireDetectionSystem()
    system.run()