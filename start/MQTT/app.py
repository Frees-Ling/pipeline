import json
import time
from copy import deepcopy
from threading import Lock
from uuid import uuid4

import paho.mqtt.client as mqtt
from flask import Flask, jsonify, render_template, request
from flask_cors import CORS
from flask_socketio import SocketIO, emit

# ====================== 配置项 ======================
BROKER = "localhost"                # MQTT 服务器地址
BROKER_PORT = 1883                  # MQTT端口
CONTROL_TOPIC = "drone/control"     # 发送控制指令的MQTT主题
STATUS_TOPIC = "drone/status"       # 接收无人机状态的MQTT主题
HTTP_PORT = 5051                    # Web服务端口
DEBUG_MODE = False                  # Flask调试模式

# ====================== 初始化默认状态 ======================
# 无人机未连接时前端显示的默认状态数据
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

# ====================== Flask & SocketIO 初始化 ======================
# Flask Web 服务实例
app = Flask(__name__)
# 允许跨域访问
CORS(app)
# WebSocket 实时通信（用于前端实时刷新状态）
socketio = SocketIO(app, cors_allowed_origins="*", async_mode="threading")

# 线程锁：保证多线程访问状态数据时不冲突
status_lock = Lock()
# 存储最新的无人机状态
latest_status = default_status()
# MQTT连接状态标记
mqtt_ready = False

# ====================== MQTT 工具函数 ======================
# 判断MQTT连接是否成功
def mqtt_reason_is_success(reason_code):
    failure_flag = getattr(reason_code, "is_failure", None)
    if failure_flag is not None:
        return not bool(failure_flag)
    try:
        return int(reason_code) == 0
    except Exception:
        return str(reason_code).lower() == "success"

# ====================== 状态读写函数（线程安全） ======================
# 获取当前无人机状态快照
def get_status_snapshot():
    with status_lock:
        snapshot = deepcopy(latest_status)
    snapshot["bridge_connected"] = mqtt_ready
    return snapshot

# 更新最新状态
def set_status_snapshot(payload):
    global latest_status
    with status_lock:
        latest_status = deepcopy(payload)
        latest_status["bridge_connected"] = mqtt_ready

# ====================== MQTT 回调函数 ======================
# MQTT连接成功回调
def on_mqtt_connect(client, userdata, connect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = mqtt_reason_is_success(reason_code)
    if mqtt_ready:
        print("✅ Flask 已连接 MQTT Broker")
        # 订阅无人机状态主题
        client.subscribe(STATUS_TOPIC)
    else:
        print(f"❌ Flask 连接 MQTT 失败，返回码: {reason_code}")

# MQTT断开连接回调
def on_mqtt_disconnect(client, userdata, disconnect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = False
    print(f"⚠️ Flask MQTT 断开连接，返回码: {reason_code}")

# 收到MQTT消息（无人机状态）
def on_mqtt_message(client, userdata, msg):
    try:
        # 解析状态JSON
        payload = json.loads(msg.payload.decode("utf-8"))
    except json.JSONDecodeError as exc:
        print(f"❌ 状态消息不是合法 JSON: {exc}")
        return

    # 更新本地状态
    set_status_snapshot(payload)
    # 通过WebSocket推送给前端页面
    socketio.emit("status_update", get_status_snapshot())

# ====================== MQTT客户端初始化 ======================
mqtt_client = mqtt.Client(
    callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
    protocol=mqtt.MQTTv311,
)
mqtt_client.on_connect = on_mqtt_connect
mqtt_client.on_disconnect = on_mqtt_disconnect
mqtt_client.on_message = on_mqtt_message

# 启动MQTT客户端
def start_mqtt_bridge():
    try:
        mqtt_client.reconnect_delay_set(min_delay=1, max_delay=3)
        mqtt_client.connect(BROKER, BROKER_PORT, 60)
        mqtt_client.loop_start()
    except Exception as exc:
        print(f"❌ Flask MQTT 启动失败: {exc}")

# ====================== WebSocket 连接事件 ======================
# 前端连接WebSocket
@socketio.on("connect")
def handle_socket_connect():
    print("🔗 前端 Socket.IO 已连接")
    # 连接后立即发送一次当前状态
    emit("status_update", get_status_snapshot())

# 前端断开WebSocket
@socketio.on("disconnect")
def handle_socket_disconnect():
    print("🔌 前端 Socket.IO 已断开")

# ====================== Web 路由 ======================
# 主页
@app.route("/")
def index():
    return render_template("index.html")

# 获取当前状态API
@app.route("/api/status")
def api_status():
    return jsonify(get_status_snapshot())

# 允许发送的指令列表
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

# 发送控制指令API
@app.route("/cmd/<command>", methods=["POST"])
def send_command(command):
    # 不支持的指令
    if command not in ALLOWED_COMMANDS:
        return jsonify({"status": "error", "message": f"不支持的命令: {command}"}), 404

    # 获取前端请求参数
    body = request.get_json(silent=True) or {}
    # 构造MQTT消息体（带请求ID、时间戳）
    envelope = {
        "command": command,
        "request_id": body.get("request_id") or str(uuid4()),
        "requested_at": time.time(),
        **body,
    }
    envelope["command"] = command

    # 发布指令到MQTT
    result = mqtt_client.publish(CONTROL_TOPIC, json.dumps(envelope, ensure_ascii=False), qos=1)
    # 发布失败
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        message = f"MQTT 发布失败，错误码: {result.rc}"
        print(f"❌ {message}")
        return jsonify({"status": "error", "message": message, "payload": envelope}), 503

    # 发布成功
    print(f"📤 已转发控制命令: {command} -> {envelope}")
    return jsonify(
        {
            "status": "queued",
            "message": "命令已发送到无人机控制通道",
            "payload": envelope,
        }
    )

# ====================== 程序入口 ======================
if __name__ == "__main__":
    print("🚀 启动 Flask 控制桥...")
    start_mqtt_bridge()
    # 启动Web服务
    socketio.run(app, host="0.0.0.0", port=HTTP_PORT, debug=DEBUG_MODE, use_reloader=False)