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
from transitions import Machine
from typing import Optional
 
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)
 
class SensorReading(BaseModel):
    ir:      float = 0.0
    temp:    Optional[float] = None
    lat:     Optional[float] = None
    lng:     Optional[float] = None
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
        self._capture_queue       = queue.Queue()
        self._heartbeat           = time.time()
        self._watchdog_timeout    = config.WATCHDOG_TIMEOUT
 
        self.sensor_data          = {}
 
        self.states = ['init', 'scanning', 'possible_fire', 'fire_detected', 'alerting', 'fault']
 
        self.machine = Machine(model=self, states=self.states, initial='init')
 
        self.machine.add_transition('start', 'init', 'scanning')
        self.machine.add_transition('fire_seen', 'scanning', 'possible_fire')
        self.machine.add_transition('streak_hit', 'possible_fire', 'fire_detected')
        self.machine.add_transition('streak_reset', 'possible_fire', 'scanning')
        self.machine.add_transition('alert_sent', 'fire_detected', 'alerting')
        self.machine.add_transition('cooldown_passed', 'alerting', 'scanning')
        self.machine.add_transition('fault',    '*',    'fault')
        self.machine.add_transition('recover',  'fault',    'scanning')
 
        self.comms = MQTTCommsManager()
        self.comms.connect()
        self.comms.connect_serial()
        self.comms.start_serial_reader()
        self.comms.set_capture_callback(self.capture)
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
        self.ir_correction = np.array([[0.55, 0.0, 0.0],
                                      [0.0, 1.0, 0.0],
                                      [0.0, 0.0, 0.85]], dtype=np.float32)
 
        self.start()
   
    def on_enter_scanning(self):
        logger.info("State: SCANNING")
 
    def on_enter_possible_fire(self):
        logger.info("State: POSSIBLE FIRE")
   
    def on_enter_fire_detected(self):
        logger.info("State: FIRE DETECTED")
   
    def on_enter_alerting(self):
        logger.info("State: ALERTING")
        self.prev_photo_taken = time.time()
 
    def on_enter_fault(self):
        logger.error("State: FAULT")

    def correct_ir(self, frame):
        corrected = cv2.transform(frame, self.ir_correction)
        return np.clip(corrected, 0, 255).astype(np.uint8)
 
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
            if self.state == 'scanning':
                self.fire_seen()
                return
        else:
            if self.state == 'possible_fire':
                self.streak_reset()
            self.frame_streak = 0
       
        if self.state == 'possible_fire' and self.frame_streak >= self.FRAMES_REQUIRED:
            self.streak_hit()
 
        if self.state == 'fire_detected':
            if time.time() - self.prev_photo_taken > self.photo_cooldown:
                filename = os.path.join(self.photo_save_dir, f"fire_{int(time.time())}.jpg")
                cv2.imwrite(filename, frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                self.prev_photo_taken = time.time()
                logger.info(f"Fire image saved: {filename}")
                with self._sensor_lock:
                    data = dict(self.sensor_data)
                self.comms.publish_alert("FIRE_DETECTED", cls_conf, data)
                self.comms.publish_image(filename)
                self.alert_sent()
       
        if self.state == 'alerting':
            if time.time() - self.prev_photo_taken > self.photo_cooldown:
                self.cooldown_passed()
   
    def _start_watchdog(self):
        def _watchdog():
            while True:
                time.sleep(1)
                if time.time() - self._heartbeat > self._watchdog_timeout:
                    logger.error("Watchdog timeout — no heartbeat received")
                    if self.state != 'fault':
                        self.fault()
        t = threading.Thread(target=_watchdog, daemon=True)
        t.start()
 
    def capture(self):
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
        self._start_watchdog()
        try:
            while True:
                if self.cap is not None:
                    try:
                        frame = self.cap.capture_array()
                        frame = self.correct_ir(frame)
                        ## frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    except Exception as e:
                        logger.error(f"Frame capture failed: {e}")
                        self.fault()
                        self._heartbeat = time.time()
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
 
                self._heartbeat = time.time()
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