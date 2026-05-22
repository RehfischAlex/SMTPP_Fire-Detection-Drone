# backend_config.py

# MQTT Broker
BROKER = "broker.hivemq.com"
PORT   = 1883

# Topics
TOPIC_ALERT   = "fire/alert/smtpp"
TOPIC_IMAGE   = "fire/image/smtpp"
TOPIC_SENSORS = "fire/sensors/smtpp"
TOPIC_GIMBAL  = "fire/gimbal/smtpp"
TOPIC_CAPTURE = "fire/capture/smtpp"
TOPIC_STATUS  = "fire/status/smtpp"

# MQTT Reconnect
FIRST_RECONNECT_DELAY = 1
RECONNECT_RATE        = 2
MAX_RECONNECT_COUNT   = 12
MAX_RECONNECT_DELAY   = 60

# Images
IMAGE_SAVE_DIR = "received_images"