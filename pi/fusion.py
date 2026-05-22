# fusion.py

import cv2
import os
import time
import logging
from fire_system_SM import FireDetectionSystem
import config

logger = logging.getLogger(__name__)

class FusionSystem(FireDetectionSystem):
    def __init__(self):
        super().__init__()
        self.ir_threshold   = config.IR_THRESHOLD
        self.temp_threshold = config.TEMP_THRESHOLD

    def handle_detection(self, frame, cls_label, cls_conf, boxes_drawn):
        # Sensor gate — IR always present, temp may be None
        ir_triggered   = self.sensor_data.get("ir", 0) > self.ir_threshold
        temp           = self.sensor_data.get("temp")
        temp_triggered = temp is not None and temp > self.temp_threshold
        sensor_triggered = ir_triggered or temp_triggered

        # Vision + sensor must both agree to progress state
        if cls_label == config.FIRE_CLASS_NAME and cls_conf > self.classify_conf and boxes_drawn > 0 and sensor_triggered:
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
                    data['timestamp'] = int(time.time())
                self._heartbeat = time.time()
                self.comms.publish_alert("FIRE_DETECTED", cls_conf, data)
                self.comms.publish_image(filename)
                self.alert_sent()

        if self.state == 'alerting':
            if time.time() - self.prev_photo_taken > self.photo_cooldown:
                self.cooldown_passed()


if __name__ == "__main__":
    system = FusionSystem()
    system.run()