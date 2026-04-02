from flask import Flask, render_template
import paho.mqtt.client as mqtt

app = Flask(__name__)

BROKER = "localhost"
TOPIC = "drone/control"

mqtt_client = mqtt.Client()
mqtt_client.connect(BROKER, 1883, 60)

@app.route('/')
def index():
    return render_template("index.html")

@app.route('/cmd/<command>')
def send_command(command):
    mqtt_client.publish(TOPIC, command)
    return f"发送指令: {command}"

if __name__ == '__main__':
    app.run(host="0.0.0.0", port=5050)