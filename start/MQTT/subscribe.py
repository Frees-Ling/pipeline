import sys
import paho.mqtt.client as mqtt
from pathlib import Path

from ways.tool import MainControl

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

control = MainControl(port="/dev/cu.usbserial-130", baudrate="115200")

sys.path.append(str(Path(__file__).parent))

from ways import tool

control = tool.MainControl()

BROKER = "localhost"
TOPIC = "drone/control"

def on_connect(client, userdata, flags, rc):
    print("✅ 已连接 MQTT")
    client.subscribe(TOPIC)

def on_message(client, userdata, msg):
    command = msg.payload.decode()
    print(f"📩 收到指令: {command}")

    if command == "takeoff":
        print("🚁 起飞逻辑")
    elif command == "forward":
        print("➡️ 前进逻辑")
    elif command == "land":
        print("🛬 降落逻辑")

client = mqtt.Client(protocol=mqtt.MQTTv311)
client.on_connect = on_connect
client.on_message = on_message

client.connect(BROKER, 1883, 60)
client.loop_forever()