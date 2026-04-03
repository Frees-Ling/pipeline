import sys
import asyncio
import json
import paho.mqtt.client as mqtt
from pathlib import Path

from ways.tool import MainControl

sys.path.append(str(Path(__file__).parent))

control = MainControl(port="/dev/cu.usbserial-110", baudrate="115200")

BROKER = "localhost"
TOPIC = "drone/control"
STATUS_TOPIC = "drone/status"

# MQTT客户端用于发布状态
status_client = mqtt.Client()
status_client.connect(BROKER, 1883, 60)

def publish_status(status):
    status_client.publish(STATUS_TOPIC, json.dumps(status))
    print(f"📤 发布状态: {status}")

async def get_status():
    try:
        # 获取当前位置
        try:
            async for pos in control.drone.telemetry.position_velocity_ned():
                altitude = -pos.position.down_m
                break
        except:
            altitude = 0
        
        # 获取是否解锁
        try:
            async for armed_state in control.drone.telemetry.armed():
                armed = armed_state
                break
        except:
            armed = False
        
        # 获取飞行状态 (简化)
        flying = altitude > 0.1
        
        return {
            "altitude": round(altitude, 2),
            "armed": armed,
            "flying": flying,
            "timestamp": asyncio.get_event_loop().time()
        }
    except Exception as e:
        print(f"❌ 获取状态失败: {e}")
        return {"error": str(e), "timestamp": asyncio.get_event_loop().time()}

async def status_publisher():
    while True:
        status = await get_status()
        publish_status(status)
        await asyncio.sleep(1)  # 每秒发布一次

# 启动状态发布器
status_task = None

def on_connect(client, userdata, flags, rc):
    print("✅ 已连接 MQTT")
    client.subscribe(TOPIC)

def on_message(client, userdata, msg):
    payload = msg.payload.decode()
    print(f"📩 收到指令: {payload}")

    try:
        # 尝试解析为JSON
        data = json.loads(payload)
        command = data.get('command', payload)
        extra = data
    except json.JSONDecodeError:
        command = payload
        extra = {}

    # 在事件循环中运行异步任务
    asyncio.run_coroutine_threadsafe(handle_command(command, extra), loop)

async def handle_command(command, extra):
    try:
        print(f"🔄 开始执行指令: {command}")
        if command == "arm":
            print("🔓 执行解锁")
            await control.connect()  # 连接无人机
            await control.arm()
            print("✅ 解锁成功")
            publish_status({"armed": True, "message": "无人机已解锁"})
        elif command == "disarm":
            print("🔒 执行上锁")
            await control.disarm()
            print("✅ 上锁成功")
            publish_status({"armed": False, "message": "无人机已上锁"})
        elif command == "takeoff":
            height = extra.get('altitude', 1.0)
            print(f"🚁 执行起飞，高度: {height}m")
            await control.takeoff(height=height)
            print("✅ 起飞成功")
            publish_status({"flying": True, "altitude": height, "message": f"已起飞至{height}m"})
        elif command == "forward":
            distance = extra.get('distance', 1.0)  # 默认1m
            print(f"➡️ 执行前进，距离: {distance}m")
            await control.forword(distance)
            print("✅ 前进成功")
            publish_status({"message": f"前进{distance}m完成"})
        elif command == "land":
            print("🛬 执行降落")
            await control.land()
            print("✅ 降落成功")
            publish_status({"flying": False, "altitude": 0, "message": "降落完成"})
        elif command == "hover":
            seconds = extra.get('seconds', 1)
            print(f"⏸️ 执行悬停，时间: {seconds}s")
            await control.hover(seconds)
            print("✅ 悬停成功")
            publish_status({"message": f"悬停{seconds}秒完成"})
        elif command == "emergency":
            print("🚨 执行紧急停止")
            await control.land()  # 紧急降落
            print("✅ 紧急停止成功")
            publish_status({"emergency": True, "message": "紧急停止"})
        else:
            print(f"❓ 未知指令: {command}")
            publish_status({"error": f"未知指令: {command}"})
        print(f"🏁 指令 {command} 执行完成")
    except Exception as e:
        print(f"❌ 执行指令失败: {command}, 错误: {e}")
        import traceback
        traceback.print_exc()
        publish_status({"error": f"指令{command}失败: {str(e)}"})

client = mqtt.Client(protocol=mqtt.MQTTv311)
client.on_connect = on_connect
client.on_message = on_message

client.connect(BROKER, 1883, 60)
client.loop_start()  # 启动MQTT循环线程

# 启动异步任务来运行无人机连接等
async def main():
    global status_task
    print("🚀 启动无人机控制系统")
    
    # 连接无人机
    try:
        await control.connect()
        print("✅ 无人机连接成功")
    except Exception as e:
        print(f"❌ 无人机连接失败: {e}")
        return
    
    # 启动状态发布器
    status_task = asyncio.create_task(status_publisher())
    
    # 保持运行
    while True:
        await asyncio.sleep(1)

if __name__ == '__main__':
    asyncio.run(main())