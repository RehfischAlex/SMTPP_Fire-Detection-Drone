#config file
 
#Mqtt broker
BROKER = "broker.hivemq.com"
PORT = 1883
 
#topics
TOPIC_SENSORS = "fire/sensors/smtpp"
TOPIC_IMAGE = "fire/image/smtpp"
TOPIC_ALERT = "fire/alert/smtpp"
TOPIC_GIMBAL = "fire/gimbal/smtpp"
TOPIC_CAPTURE = "fire/capture/smtpp"
TOPIC_STATUS = "fire/status/smtpp"
 
#Serial
SERIAL_PORT = "/dev/ttyUSB0"  # update for Pi
BAUD_RATE = 115200
 
#MQTT Reconnect settings
FIRST_RECONNECT_DELAY = 1
RECONNECT_RATE = 2
MAX_RECONNECT_COUNT = 12
MAX_RECONNECT_DELAY = 60
 
# Model paths
CLASSIFY_MODEL_PATH = "runs/classify/fire_detector_v15/weights/best.pt"
DETECT_MODEL_PATH   = "runs/detect/fire_detector_detect_v1/weights/best.pt"
 
# Detection thresholds
DETECT_CONF   = 0.60
CLASSIFY_CONF = 0.90
FRAMES_REQUIRED = 3
 
# Photo settings
PHOTO_SAVE_DIR    = "fire_photos"
CURRENT_PHOTO_DIR = "current_frame"
PHOTO_COOLDOWN    = 15  # seconds
 
# Sensor fusion thresholds
IR_THRESHOLD   = 1000
TEMP_THRESHOLD = 40
 
# Watch dog
WATCHDOG_TIMEOUT = 5 # seconds

#Fault Recovery
FAULT_RECOVERY_DELAY = 10  # seconds before retry

#
FIRE_CLASS_NAME = "fire"
FAULT_MAX_RETRIES = 5