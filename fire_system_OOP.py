import cv2
from ultralytics import YOLO
import serial
import json
import time
import os
from comms import MQTTCommsManager
import logging
import config

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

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

        self.comms = MQTTCommsManager()
        self.comms.connect()

        self.classify_model = YOLO(self.classify_model_path)
        self.detect_model = YOLO(self.detection_model_path)

        os.makedirs(self.photo_save_dir, exist_ok=True)
        os.makedirs(self.current_photo_dir, exist_ok=True)

        self.cap = cv2.VideoCapture(0)

        try:
            self.ser = serial.Serial(port=self.serial_port, baudrate=self.baud_rate, timeout=1)
            logger.info(f"Connected to ESP32 on {self.serial_port}")
        except serial.SerialException as e:
            logger.error(f"Serial error: {e}")
            self.ser = None

        self.frame_streak = 0
        self.prev_photo_taken = 0
        self.sensor_data = {}

    def read_sensors(self):
        if self.ser is not None:
            try:
                line = self.ser.readline().decode('utf-8').strip()
                self.sensor_data = json.loads(line)
            except json.JSONDecodeError as e:
                logger.warning(f"Bad JSON from serial: {e}")

    def run_models(self, frame):
        cls_result = self.classify_model(frame, verbose=False)
        cls_label = cls_result[0].names[cls_result[0].probs.top1]
        cls_conf = cls_result[0].probs.top1conf.item()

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
            status = f"FIRE DETECTED — {cls_conf:.1%}"
            status_colour = (0, 0, 255)
            if time.time() - self.prev_photo_taken > self.photo_cooldown:
                filename = os.path.join(self.photo_save_dir, f"fire_{int(time.time())}.jpg")
                cv2.imwrite(filename, frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                self.prev_photo_taken = time.time()
                logger.info(f"Image saved to {self.photo_save_dir}, cooldown 15 seconds")
                self.comms.publish_alert("FIRE_DETECTED", cls_conf, self.sensor_data)
                self.comms.publish_image(filename)

        elif cls_label == "fire" and cls_conf > self.classify_conf:
            status = f"POSSIBLE FIRE — {cls_conf:.1%}"
            status_colour = (0, 165, 255)
        else:
            status = f"SAFE — {cls_conf:.1%}"
            status_colour = (0, 255, 0)

        cv2.rectangle(frame, (10, 10), (450, 60), (0, 0, 0), -1)
        cv2.putText(frame, status, (15, 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, status_colour, 2)
        cv2.imshow("Fire Detection - Live Test", frame)

    def run(self):
        while True:
            ret, frame = self.cap.read()
            if not ret:
                logger.error("Failed to read frame")
                break

            self.read_sensors()
            cls_label, cls_conf, boxes_drawn = self.run_models(frame)
            self.handle_detection(frame, cls_label, cls_conf, boxes_drawn)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break

            if key == ord('p'):
                filename2 = os.path.join(self.current_photo_dir, f"current_frame_{int(time.time())}.jpg")
                cv2.imwrite(filename2, frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
                self.prev_photo_taken = time.time()
                logger.info(f"Image saved to {self.current_photo_dir}")
                self.comms.publish_alert("MANUAL_CAPTURE", cls_conf, self.sensor_data)
                self.comms.publish_image(filename2)

            if key == ord('c'):
                for f in os.listdir(self.photo_save_dir):
                    fp = os.path.join(self.photo_save_dir, f)
                    if os.path.isfile(fp):
                        os.remove(fp)
                for f in os.listdir(self.current_photo_dir):
                    fp = os.path.join(self.current_photo_dir, f)
                    if os.path.isfile(fp):
                        os.remove(fp)
                logger.info("Fire folder cleared")

        self.cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    system = FireDetectionSystem()
    system.run()