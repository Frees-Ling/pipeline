import json
import time
from copy import deepcopy
from threading import Lock
from uuid import uuid4

import paho.mqtt.client as mqtt
from flask import Flask, jsonify, render_template, request, send_from_directory
from flask_cors import CORS
from flask_socketio import SocketIO, emit

from mqtt_settings import (
    BROKER,
    BROKER_PORT,
    CAPTURE_ROOT,
    CONTROL_TOPIC,
    DEBUG_MODE,
    DEFAULT_FORWARD_DISTANCE,
    DEFAULT_KEYFRAME_INTERVAL_MS,
    DEFAULT_TAKEOFF_ALTITUDE,
    DEFAULT_VIDEO_CHANGE_THRESHOLD,
    DEFAULT_VIDEO_SAMPLE_INTERVAL_MS,
    DEFAULT_VIDEO_SCENE,
    DEFAULT_VIDEO_STREAM_URL,
    HEARTBEAT_APP_TOPIC,
    HEARTBEAT_INTERVAL_SECONDS,
    HEARTBEAT_SUBSCRIBER_TOPIC,
    HEARTBEAT_TIMEOUT_SECONDS,
    HTTP_PORT,
    MQTT_KEEPALIVE,
    MQTT_RECONNECT_MAX_SECONDS,
    MQTT_RECONNECT_MIN_SECONDS,
    MQTT_TRANSPORT,
    STATUS_TOPIC,
)
from video_capture import VideoCaptureManager


def default_video_state():
    return {
        "stream_url": DEFAULT_VIDEO_STREAM_URL,
        "capture_active": False,
        "scene": DEFAULT_VIDEO_SCENE,
        "sample_interval_ms": DEFAULT_VIDEO_SAMPLE_INTERVAL_MS,
        "keyframe_interval_ms": DEFAULT_KEYFRAME_INTERVAL_MS,
        "change_threshold": DEFAULT_VIDEO_CHANGE_THRESHOLD,
        "blur_threshold": 35.0,
        "dark_threshold": 28.0,
        "bright_threshold": 225.0,
        "last_frame_at": 0.0,
        "last_capture_at": 0.0,
        "last_capture_reason": "待机",
        "last_capture_path": "",
        "capture_count": 0,
        "saved_frames": [],
    }


def default_status():
    now = time.time()
    return {
        "timestamp": now,
        "bridge_connected": False,
        "connected": False,
        "device_online": False,
        "armed": False,
        "flying": False,
        "busy": False,
        "emergency": False,
        "altitude": 0.0,
        "target_altitude": DEFAULT_TAKEOFF_ALTITUDE,
        "target_forward_distance": DEFAULT_FORWARD_DISTANCE,
        "battery": 87.0,
        "control_state": "等待无人机连接",
        "position": {"north": 0.0, "east": 0.0, "down": 0.0},
        "global_position": {
            "latitude": 0.0,
            "longitude": 0.0,
            "absolute_altitude": 0.0,
            "relative_altitude": 0.0,
        },
        "speed": {"horizontal": 0.0, "vertical": 0.0, "ascend": 0.0, "descend": 0.0},
        "attitude": {"yaw": 0.0, "roll": 0.0, "pitch": 0.0, "tilt": 0.0},
        "health": {"local_position_ok": False, "armable": False},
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
        "mqtt": {
            "broker": BROKER,
            "port": BROKER_PORT,
            "keepalive": MQTT_KEEPALIVE,
            "control_topic": CONTROL_TOPIC,
            "status_topic": STATUS_TOPIC,
            "app_heartbeat_topic": HEARTBEAT_APP_TOPIC,
            "subscriber_heartbeat_topic": HEARTBEAT_SUBSCRIBER_TOPIC,
            "subscriber_online": False,
            "last_bridge_heartbeat": 0.0,
            "last_subscriber_heartbeat": 0.0,
        },
        "video": default_video_state(),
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
bridge_heartbeat_at = 0.0
subscriber_heartbeat_at = 0.0
subscriber_heartbeat_payload: dict[str, object] = {}
heartbeat_task_started = False


def mqtt_reason_is_success(reason_code):
    failure_flag = getattr(reason_code, "is_failure", None)
    if failure_flag is not None:
        return not bool(failure_flag)
    try:
        return int(reason_code) == 0
    except Exception:
        return str(reason_code).lower() == "success"


def nested_merge(base, updates, nested_keys):
    merged = deepcopy(base)
    for key, value in updates.items():
        if key in nested_keys and isinstance(value, dict) and isinstance(merged.get(key), dict):
            child = deepcopy(merged[key])
            child.update(deepcopy(value))
            merged[key] = child
        else:
            merged[key] = deepcopy(value)
    return merged


def subscriber_online():
    return subscriber_heartbeat_at > 0 and (time.time() - subscriber_heartbeat_at) <= HEARTBEAT_TIMEOUT_SECONDS


def apply_local_overrides(snapshot):
    snapshot["bridge_connected"] = mqtt_ready
    snapshot["device_online"] = bool(snapshot.get("connected"))
    mqtt_state = snapshot.get("mqtt", {})
    mqtt_state.update(
        {
            "broker": BROKER,
            "port": BROKER_PORT,
            "keepalive": MQTT_KEEPALIVE,
            "control_topic": CONTROL_TOPIC,
            "status_topic": STATUS_TOPIC,
            "app_heartbeat_topic": HEARTBEAT_APP_TOPIC,
            "subscriber_heartbeat_topic": HEARTBEAT_SUBSCRIBER_TOPIC,
            "subscriber_online": subscriber_online(),
            "last_bridge_heartbeat": bridge_heartbeat_at,
            "last_subscriber_heartbeat": subscriber_heartbeat_at,
        }
    )
    if subscriber_heartbeat_payload:
        mqtt_state["subscriber_payload"] = deepcopy(subscriber_heartbeat_payload)
    snapshot["mqtt"] = mqtt_state
    snapshot["video"] = video_manager.get_state()
    snapshot["timestamp"] = time.time()
    return snapshot


def get_status_snapshot():
    with status_lock:
        snapshot = deepcopy(latest_status)
    return apply_local_overrides(snapshot)


def set_status_snapshot(payload):
    global latest_status
    nested_keys = {
        "position",
        "global_position",
        "speed",
        "attitude",
        "health",
        "environment",
        "mission",
        "mqtt",
        "video",
        "last_command",
    }
    with status_lock:
        latest_status = nested_merge(latest_status, payload, nested_keys)
        latest_status = apply_local_overrides(latest_status)


def emit_status_update():
    socketio.emit("status_update", get_status_snapshot())


def on_video_state_change(video_state):
    global latest_status
    with status_lock:
        latest_status["video"] = deepcopy(video_state)
        latest_status = apply_local_overrides(latest_status)
    emit_status_update()


def log_video(message, level="info"):
    level_map = {"warning": "warning", "success": "success", "error": "error"}
    entry = {
        "timestamp": time.time(),
        "time_label": time.strftime("%H:%M:%S"),
        "level": level_map.get(level, "info"),
        "message": f"[视频] {message}",
    }
    with status_lock:
        logs = latest_status.get("logs", [])
        latest_status["logs"] = (logs + [entry])[-40:]
    emit_status_update()
    print(f"[{entry['time_label']}] [{level.upper()}] [视频] {message}")


video_manager = VideoCaptureManager(CAPTURE_ROOT, state_callback=on_video_state_change, logger=log_video)


def build_heartbeat_payload(service, online, **extra):
    return {
        "service": service,
        "online": bool(online),
        "timestamp": time.time(),
        **extra,
    }


def publish_bridge_heartbeat():
    global bridge_heartbeat_at
    bridge_heartbeat_at = time.time()
    if not mqtt_ready:
        return
    payload = build_heartbeat_payload(
        "bridge",
        True,
        http_port=HTTP_PORT,
        connected=get_status_snapshot().get("connected", False),
    )
    mqtt_client.publish(HEARTBEAT_APP_TOPIC, json.dumps(payload, ensure_ascii=False), qos=0, retain=True)


def heartbeat_loop():
    while True:
        publish_bridge_heartbeat()
        emit_status_update()
        socketio.sleep(HEARTBEAT_INTERVAL_SECONDS)


def ensure_heartbeat_task():
    global heartbeat_task_started
    if heartbeat_task_started:
        return
    heartbeat_task_started = True
    socketio.start_background_task(heartbeat_loop)


def on_mqtt_connect(client, userdata, connect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = mqtt_reason_is_success(reason_code)
    if mqtt_ready:
        print("✅ Flask 已连接 MQTT Broker")
        client.subscribe([(STATUS_TOPIC, 0), (HEARTBEAT_SUBSCRIBER_TOPIC, 0)])
        publish_bridge_heartbeat()
    else:
        print(f"❌ Flask 连接 MQTT 失败，返回码: {reason_code}")
    emit_status_update()


def on_mqtt_disconnect(client, userdata, disconnect_flags, reason_code, properties):
    global mqtt_ready
    mqtt_ready = False
    print(f"⚠️ Flask MQTT 断开连接，返回码: {reason_code}")
    emit_status_update()


def on_status_message(msg):
    try:
        payload = json.loads(msg.payload.decode("utf-8"))
    except json.JSONDecodeError as exc:
        print(f"❌ 状态消息不是合法 JSON: {exc}")
        return
    set_status_snapshot(payload)
    emit_status_update()


def on_subscriber_heartbeat(msg):
    global subscriber_heartbeat_at, subscriber_heartbeat_payload
    try:
        payload = json.loads(msg.payload.decode("utf-8"))
    except json.JSONDecodeError:
        payload = {"online": False}

    subscriber_heartbeat_payload = payload
    if payload.get("online"):
        subscriber_heartbeat_at = float(payload.get("timestamp") or time.time())
    else:
        subscriber_heartbeat_at = 0.0
    emit_status_update()


def on_mqtt_message(client, userdata, msg):
    if msg.topic == STATUS_TOPIC:
        on_status_message(msg)
        return
    if msg.topic == HEARTBEAT_SUBSCRIBER_TOPIC:
        on_subscriber_heartbeat(msg)


mqtt_client = mqtt.Client(
    callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
    client_id="drone-web-bridge",
    protocol=mqtt.MQTTv311,
    transport=MQTT_TRANSPORT,  # type: ignore
)
mqtt_client.on_connect = on_mqtt_connect
mqtt_client.on_disconnect = on_mqtt_disconnect
mqtt_client.on_message = on_mqtt_message


def start_mqtt_bridge():
    try:
        offline_payload = build_heartbeat_payload("bridge", False, http_port=HTTP_PORT)
        mqtt_client.will_set(HEARTBEAT_APP_TOPIC, json.dumps(offline_payload, ensure_ascii=False), qos=1, retain=True)
        mqtt_client.reconnect_delay_set(min_delay=MQTT_RECONNECT_MIN_SECONDS, max_delay=MQTT_RECONNECT_MAX_SECONDS)
        mqtt_client.connect(BROKER, BROKER_PORT, MQTT_KEEPALIVE)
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


@app.route("/api/video/frames")
def api_video_frames():
    return jsonify({"status": "success", "frames": get_status_snapshot()["video"]["saved_frames"]})


@app.route("/api/video/capture", methods=["POST"])
def api_video_capture():
    body = request.get_json(silent=True) or {}
    enabled = bool(body.get("enabled", True))
    config = {
        "stream_url": body.get("stream_url"),
        "scene": body.get("scene"),
        "sample_interval_ms": body.get("sample_interval_ms"),
        "keyframe_interval_ms": body.get("keyframe_interval_ms"),
        "change_threshold": body.get("change_threshold"),
        "blur_threshold": body.get("blur_threshold"),
        "dark_threshold": body.get("dark_threshold"),
        "bright_threshold": body.get("bright_threshold"),
    }
    if enabled:
        video_state = video_manager.start(**config)
        message = "视频流关键帧截取已启动"
    else:
        video_state = video_manager.stop()
        message = "视频流关键帧截取已停止"
    emit_status_update()
    return jsonify({"status": "success", "message": message, "video": video_state})


@app.route("/api/video/capture/manual", methods=["POST"])
def api_video_capture_manual():
    body = request.get_json(silent=True) or {}
    config = {
        "stream_url": body.get("stream_url"),
        "scene": body.get("scene"),
        "sample_interval_ms": body.get("sample_interval_ms"),
        "keyframe_interval_ms": body.get("keyframe_interval_ms"),
        "change_threshold": body.get("change_threshold"),
        "blur_threshold": body.get("blur_threshold"),
        "dark_threshold": body.get("dark_threshold"),
        "bright_threshold": body.get("bright_threshold"),
    }
    video_manager.update_config(**config)
    try:
        entry = video_manager.manual_capture(scene=body.get("scene"))
    except Exception as exc:
        return jsonify({"status": "error", "message": str(exc)}), 503
    emit_status_update()
    return jsonify({"status": "success", "message": "手动抓拍成功", "frame": entry})


@app.route("/captures/<path:filename>")
def serve_capture(filename):
    return send_from_directory(str(CAPTURE_ROOT), filename)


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
    "set_flight_profile",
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
    ensure_heartbeat_task()
    socketio.run(app, host="0.0.0.0", port=HTTP_PORT, debug=DEBUG_MODE, use_reloader=False)
