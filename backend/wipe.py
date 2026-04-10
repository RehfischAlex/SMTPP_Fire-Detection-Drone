import paho.mqtt.client as mqtt_client

client = mqtt_client.Client(mqtt_client.CallbackAPIVersion.VERSION2)
client.connect("broker.hivemq.com", 1883)
client.publish("fire/alert/smtpp", payload=None, retain=True)
client.disconnect()