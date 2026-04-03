from flask import Flask, render_template, request
import paho.mqtt.client as mqtt
import json

app = Flask(__name__)

BROKER = "localhost"
TOPIC = "drone/control"

mqtt_client = mqtt.Client()
mqtt_client.connect(BROKER, 1883, 60)

@app.route('/')
def index():
    return render_template("index.html")

@app.route('/cmd/<command>', methods=['GET', 'POST'])
def send_command(command):
    data = None
    if request.method == 'POST' and request.is_json:
        data = request.get_json()
    
    message = command
    if data:
        message = json.dumps(data)
    
    mqtt_client.publish(TOPIC, message)
    return {"status": "sent", "command": command, "data": data}

if __name__ == '__main__':
    app.run(host="0.0.0.0", port=5050)