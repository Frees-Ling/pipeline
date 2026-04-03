from flask import Flask, render_template, request
import paho.mqtt.client as mqtt
import json
from flask_socketio import SocketIO, emit
from flask_cors import CORS

app = Flask(__name__)
CORS(app)
socketio = SocketIO(app, cors_allowed_origins="*")

@socketio.on('connect')
def handle_connect():
    print("🔗 SocketIO客户端连接成功")

@socketio.on('disconnect')
def handle_disconnect():
    print("🔌 SocketIO客户端断开连接")

BROKER = "localhost"
TOPIC = "drone/control"
STATUS_TOPIC = "drone/status"

mqtt_client = mqtt.Client()
try:
    mqtt_client.connect(BROKER, 1883, 60)
    print("✅ Flask MQTT连接成功")
except Exception as e:
    print(f"❌ Flask MQTT连接失败: {e}")
    print("⚠️ 继续启动，但MQTT功能可能不工作")

def on_mqtt_message(client, userdata, msg):
    print(f"📨 Flask收到MQTT消息: {msg.topic} - {msg.payload.decode()}")
    if msg.topic == STATUS_TOPIC:
        try:
            data = json.loads(msg.payload.decode())
            socketio.emit('status_update', data)
            print(f"📤 发送SocketIO状态更新: {data}")
        except Exception as e:
            print(f"❌ 处理状态消息失败: {e}")
            print(f"❌ 解析状态消息失败: {e}")

mqtt_client.on_message = on_mqtt_message
mqtt_client.subscribe(STATUS_TOPIC)
mqtt_client.loop_start()

@app.route('/')
def index():
    return render_template("index.html")

@app.route('/cmd/<command>', methods=['GET', 'POST'])
def send_command(command):
    print(f"📨 收到命令请求: {command}, 方法: {request.method}")
    data = None
    if request.method == 'POST' and request.is_json:
        data = request.get_json()
        print(f"📄 请求数据: {data}")
    
    message = command
    if data:
        message = json.dumps(data)
    
    try:
        mqtt_client.publish(TOPIC, message)
        print(f"📤 已发布到MQTT: {message}")
    except Exception as e:
        print(f"❌ MQTT发布失败: {e}")
        return {"status": "error", "error": str(e)}, 500
    
    return {"status": "sent", "command": command, "data": data}

@socketio.on('connect')
def handle_connect():
    print('Client connected')

if __name__ == '__main__':
    try:
        print("🚀 启动Flask应用...")
        socketio.run(app, host="0.0.0.0", port=5053, debug=True)
    except Exception as e:
        print(f"❌ Flask启动失败: {e}")
        import traceback
        traceback.print_exc()