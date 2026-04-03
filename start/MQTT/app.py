import json
import time
from copy import deepcopy
from threading import Lock
from uuid import uuid4

import paho.mqtt.client as mqtt
from flask import Flask, jsonify, render_template, request
from flask_cors import CORS
from flask_socketio import SocketIO, emit


BROKER = "localhost"
BROKER_PORT = 1883
CONTROL_TOPIC = "drone/control"
STATUS_TOPIC = "drone/status"
HTTP_PORT = 5053
DEBUG_MODE = False


def default_status():
    now = time.time()
    return {
        "timestamp": now,
        "bridge_connected": False,
        "connected": False,
        "armed": False,
        "flying": False,
        "busy": False,
        "emergency": False,
        "altitude": 0.0,
        "target_altitude": 1.0,
        "battery": 0.0,
        "control_state": "等待无人机连接",
        "position": {"north": 0.0, "east": 0.0, "down": 0.0},
        "speed": {"horizontal": 0.0, "vertical": 0.0, "ascend": 0.0, "descend": 0.0},
        "attitude": {"yaw": 0.0, "roll": 0.0, "pitch": 0.0, "tilt": 0.0},
        "environment": {
            "env_temp": 16.2,
            "humidity": 68.0,
            "body_temp": 38.2,
            "co": 23.0,
            "h2s": 5.2,
            "ch4": 0.8,
            "o2": 19.6,
        },
        "mission": {"active": False, "step": "待机", "progress": 0.0},
        "last_command": {
            "name": "",
            "status": "idle",
            "message": "等待控制指令",
            "request_id": None,
            "requested_at": now,
        },
        "logs": [],
    }


app = Flask(__name__)
CORS(app)
socketio = SocketIO(app, cors_allowed_origins="*", async_mode="threading")

status_lock = Lock()
latest_status = default_status()
mqtt_ready = False


def mqtt_reason_is_success(reason_code):
    failure_flag = getattr(reason_code, "is_failure", None)
    if failure_flag is not None:
        return not bool(failure_flag)
    try:
        return int(reason_code) == 0
    except Exception:
        return str(reason_code).lower() == "success"


def get_status_snapshot():
    with status_lock:
        snapshot = deepcopy(latest_status)
    snapshot["bridge_connected"] = mqtt_ready
    return snapshot


def set_status_snapshot(payload):
    global latest_status
    with status_lock:
        latest_status = deepcopy(payload)
        latest_status["bridge_connected"] = mqtt_ready


def on_mqtt_connect(client, userdata, connect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = mqtt_reason_is_success(reason_code)
    if mqtt_ready:
        print("✅ Flask 已连接 MQTT Broker")
        client.subscribe(STATUS_TOPIC)
    else:
        print(f"❌ Flask 连接 MQTT 失败，返回码: {reason_code}")


def on_mqtt_disconnect(client, userdata, disconnect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = False
    print(f"⚠️ Flask MQTT 断开连接，返回码: {reason_code}")


def on_mqtt_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode("utf-8"))
    except json.JSONDecodeError as exc:
        print(f"❌ 状态消息不是合法 JSON: {exc}")
        return

    set_status_snapshot(payload)
    socketio.emit("status_update", get_status_snapshot())


mqtt_client = mqtt.Client(
    callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
    protocol=mqtt.MQTTv311,
)
mqtt_client.on_connect = on_mqtt_connect
mqtt_client.on_disconnect = on_mqtt_disconnect
mqtt_client.on_message = on_mqtt_message


def start_mqtt_bridge():
    try:
        mqtt_client.reconnect_delay_set(min_delay=1, max_delay=3)
        mqtt_client.connect(BROKER, BROKER_PORT, 60)
        mqtt_client.loop_start()
    except Exception as exc:
        print(f"❌ Flask MQTT 启动失败: {exc}")


@socketio.on("connect")
def handle_socket_connect():
    print("🔗 前端 Socket.IO 已连接")
    emit("status_update", get_status_snapshot())


@socketio.on("disconnect")
def handle_socket_disconnect():
    print("🔌 前端 Socket.IO 已断开")


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/status")
def api_status():
    return jsonify(get_status_snapshot())


ALLOWED_COMMANDS = {
    "arm",
    "disarm",
    "takeoff",
    "forward",
    "hover",
    "land",
    "mission",
    "emergency",
    "set_target_altitude",
}


@app.route("/cmd/<command>", methods=["POST"])
def send_command(command):
    if command not in ALLOWED_COMMANDS:
        return jsonify({"status": "error", "message": f"不支持的命令: {command}"}), 404

    body = request.get_json(silent=True) or {}
    envelope = {
        "command": command,
        "request_id": body.get("request_id") or str(uuid4()),
        "requested_at": time.time(),
        **body,
    }
    envelope["command"] = command

    result = mqtt_client.publish(CONTROL_TOPIC, json.dumps(envelope, ensure_ascii=False), qos=1)
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        message = f"MQTT 发布失败，错误码: {result.rc}"
        print(f"❌ {message}")
        return jsonify({"status": "error", "message": message, "payload": envelope}), 503

    print(f"📤 已转发控制命令: {command} -> {envelope}")
    return jsonify(
        {
            "status": "queued",
            "message": "命令已发送到无人机控制通道",
            "payload": envelope,
        }
    )


if __name__ == "__main__":
    print("🚀 启动 Flask 控制桥...")
    start_mqtt_bridge()
    socketio.run(app, host="0.0.0.0", port=HTTP_PORT, debug=DEBUG_MODE, use_reloader=False)
