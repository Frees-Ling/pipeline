from flask import Flask, render_template, request
import paho.mqtt.client as mqtt
import json
from flask_socketio import SocketIO, emit
from flask_cors import CORS

app = Flask(__name__)
CORS(app)
socketio = SocketIO(app, cors_allowed_origins="*")

BROKER = "localhost"
TOPIC = "drone/control"
STATUS_TOPIC = "drone/status"

mqtt_client = mqtt.Client()
try:
    mqtt_client.connect(BROKER, 1883, 60)
    print("✅ Flask MQTT连接成功")
except Exception as e:
    print(f"❌ Flask MQTT连接失败: {e}")

def on_mqtt_message(client, userdata, msg):
    if msg.topic == STATUS_TOPIC:
        try:
            data = json.loads(msg.payload.decode())
            socketio.emit('status_update', data)
        except Exception as e:
            print(f"❌ 解析状态消息失败: {e}")

mqtt_client.on_message = on_mqtt_message
mqtt_client.subscribe(STATUS_TOPIC)
mqtt_client.loop_start()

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

@socketio.on('connect')
def handle_connect():
    print('Client connected')

if __name__ == '__main__':
    socketio.run(app, host="0.0.0.0", port=5050, debug=True)