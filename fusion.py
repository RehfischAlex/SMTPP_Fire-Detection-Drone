from fire_system_OOP import FireDetectionSystem

class FusionSystem(FireDetectionSystem):
    def __init__(self):
        super().__init__()  # runs FireDetectionSystem's __init__
        self.ir_threshold = 1000
        self.temp_threshold = 40

    def handle_detection(self, frame, cls_label, cls_conf, boxes_drawn):
        ir_triggered = self.sensor_data.get("ir", 0) > self.ir_threshold
        temp_triggered = self.sensor_data.get("temp",0) > self.temp_threshold
        
        if cls_label == "fire" and cls_conf > self.classify_conf and boxes_drawn > 0 and (ir_triggered or temp_triggered):
            self.frame_streak += 1
        else:
            self.frame_streak = 0
        
        # rest is identical — call parent's display logic
        super().handle_detection(frame, cls_label, cls_conf, boxes_drawn)

if __name__ == "__main__":
    system = FusionSystem()
    system.run()