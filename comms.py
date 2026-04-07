import time
import base64
import serial
from paho.mqtt import client as mqtt_client

BROKER = "broker.hivemq.com"
PORT = 1883
TOPIC_SENSORS = "fire/sensors/smtpp"
TOPIC_IMAGE = "fire/image/smtpp"
TOPIC_ALERT = "fire/alert/smtpp"
TOPIC_GIMBAL = "fire/gimbal/smtpp"

SERIAL_PORT = "/dev/ttyUSB0"  # update for Pi
BAUD_RATE = 115200

FIRST_RECONNECT_DELAY = 1
RECONNECT_RATE = 2
MAX_RECONNECT_COUNT = 12
MAX_RECONNECT_DELAY = 60

ser = None

def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        print("Connected to broker")
        client.subscribe(TOPIC_GIMBAL)
        print(f"Subscribed to {TOPIC_GIMBAL}")
    else:
        print(f"Failed to connect, code {reason_code}")

def on_disconnect(client, userdata, flags, reason_code, properties):
    print(f"Disconnected: {reason_code}")
    reconnect_count, reconnect_delay = 0, FIRST_RECONNECT_DELAY
    while reconnect_count < MAX_RECONNECT_COUNT:
        time.sleep(reconnect_delay)
        try:
            client.reconnect()
            print("Reconnected")
            return
        except Exception as e:
            print(f"Reconnect failed: {e}")
        reconnect_delay = min(reconnect_delay * RECONNECT_RATE, MAX_RECONNECT_DELAY)
        reconnect_count += 1
    print("Reconnect failed, giving up")

def on_message(client, userdata, msg):
    if msg.topic == TOPIC_GIMBAL and ser:
        cmd = msg.payload.decode()
        ser.write(cmd.encode())
        print(f"Gimbal command forwarded: {cmd}")

def publish_sensors(client, sensor_data):
    result = client.publish(TOPIC_SENSORS, sensor_data)
    if result[0] == 0:
        print(f"Sensors published")
    else:
        print("Sensor publish failed")

def publish_image(client, image_path):
    with open(image_path, "rb") as f:
        encoded = base64.b64encode(f.read()).decode()
    result = client.publish(TOPIC_IMAGE, encoded)
    if result[0] == 0:
        print(f"Image published")
    else:
        print("Image publish failed")

def publish_alert(client, status, confidence, sensor_data):
    import json
    payload = json.dumps({
        "status": status,
        "confidence": confidence,
        "timestamp": int(time.time()),
        "sensor_data": sensor_data
    })
    result = client.publish(TOPIC_ALERT, payload)
    if result[0] == 0:
        print(f"Alert published: {status}")
    else:
        print("Alert publish failed")

ser = None

client = mqtt_client.Client(mqtt_client.CallbackAPIVersion.VERSION2)
client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message
client.connect(BROKER, PORT)
client.loop_start()

def run():
    global ser
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print(f"Serial connected on {SERIAL_PORT}")
    except:
        print("No serial connection")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("Shutting down")
    finally:
        client.disconnect()
        client.loop_stop()

if __name__ == '__main__':
    run()