
from flask import Flask, render_template, jsonify, request
from flask_cors import CORS
import paho.mqtt.client as mqtt
import json
import requests

app = Flask(__name__)
# 允许跨域（如果需要）
CORS(app)

# ========== MQTT 配置 ==========
BROKER = "localhost"
PORT = 1883
TOPIC = "drone/control"

# 创建 MQTT 客户端
mqtt_client = mqtt.Client(protocol=mqtt.MQTTv311)

# 连接 MQTT Broker
try:
    mqtt_client.connect(BROKER, PORT, 60)
    mqtt_client.loop_start()
    print(f"✅ 已连接到 MQTT Broker: {BROKER}:{PORT}")
except Exception as e:
    print(f"❌ MQTT 连接失败: {e}")

# ========== Flask 路由 ==========

@app.route('/')
def index():
    """渲染主页面"""
    return render_template("index.html")


@app.route('/cmd/<command>', methods=['POST'])
def send_command(command):
    """
    接收前端指令，转发到 MQTT

    支持的指令:
    - arm: 解锁
    - disarm: 执行任务  
    - takeoff: 起飞（可带 altitude 参数）
    - land: 降落
    - forward: 前进
    - hover: 悬停
    - emergency: 紧急停止
    - altitude: 设置起飞高度
    """
    try:
        # 获取 POST 数据（如果有）
        data = request.get_json() or {}

        # 构建 MQTT 消息
        payload = {
            "command": command,
            "timestamp": data.get("timestamp"),
            "params": {k: v for k, v in data.items() if k not in ["command", "timestamp"]}
        }

        # 发布到 MQTT
        mqtt_client.publish(TOPIC, json.dumps(payload))

        print(f"📤 已转发到 MQTT [{TOPIC}]: {payload}")

        return jsonify({
            "status": "success",
            "command": command,
            "mqtt_topic": TOPIC,
            "payload": payload
        })

    except Exception as e:
        print(f"❌ 错误: {e}")
        return jsonify({
            "status": "error",
            "message": str(e)
        }), 500


@app.route('/status')
def get_status():
    """获取无人机状态（可选）"""
    return jsonify({
        "connected": mqtt_client.is_connected(),
        "broker": f"{BROKER}:{PORT}",
        "topic": TOPIC
    })


if __name__ == '__main__':
    # 运行 Flask 服务
    app.run(host="0.0.0.0", port=5050, debug=True)
    
    
# // 普通指令
# {
#     "command": "takeoff",
#     "timestamp": 1712054400000,
#     "params": {
#         "altitude": 2.5
#     }
# }

# // 上传高度
# {
#     "command": "altitude",
#     "timestamp": 1712054400000,
#     "params": {
#         "altitude": 3.0,
#         "unit": "m"
#     }
# }