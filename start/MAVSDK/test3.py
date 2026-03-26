import asyncio
import csv
import io
import os
import anyio
import math
import time

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ================= PID 控制器（工业级） =================
class PID:
    def __init__(self, kp, ki, kd, limit=2.0, i_limit=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.limit = limit
        self.i_limit = i_limit

        self.integral = 0
        self.last_error = 0
        self.last_derivative = 0

    def update(self, error, dt):
        # 积分
        self.integral += error * dt
        self.integral = max(min(self.integral, self.i_limit), -self.i_limit)

        # 微分（低通滤波）
        derivative = (error - self.last_error) / dt if dt > 0 else 0
        derivative = 0.7 * self.last_derivative + 0.3 * derivative

        self.last_error = error
        self.last_derivative = derivative

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        return max(min(output, self.limit), -self.limit)


# ================= 工具函数 =================
def get_current_waypoint(waypoints, t):
    return next((wp for wp in waypoints if t <= wp[0]), None)


# ================= 主程序 =================
async def run():

    connection_string = 'udp://:14540'
    # connection_string = 'serial:///dev/ttyUSB0:115200'
    # connection_string = "serial:///dev/cu.usbserial-110:115200"

    drone = System()

    print("🔌 连接飞控中...")

    try:
        await drone.connect(system_address=connection_string)
    except Exception as e:
        print("❌ 连接失败:", e)
        print("👉 检查串口 / UDP / 飞控电源")
        return

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 飞控已连接")
            break

    print("🧠 等待自检...")

    async for health in drone.telemetry.health():
        print("Health:", health)

        if (
            health.is_gyrometer_calibration_ok and
            health.is_accelerometer_calibration_ok and
            health.is_local_position_ok
        ):
            print("✅ 自检通过")
            break

        await asyncio.sleep(0.5)

    # ================= PID =================
    pid_x = PID(1.0, 0.0, 0.4)
    pid_y = PID(1.0, 0.0, 0.4)
    pid_z = PID(1.2, 0.0, 0.5)
    pid_yaw = PID(2.0, 0.0, 0.3, limit=60)

    # ================= 轨迹 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    # async with await anyio.open_file(csv_path, "r") as f:
    #     content = await f.read()
    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    waypoints = [
        (
            float(r["t"]),
            float(r["px"]),
            float(r["py"]),
            -float(r["pz"]),
            float(r["yaw"]),
        )
        for r in csv.DictReader(io.StringIO(content))
    ]

    print("🚀 发送初始 setpoint")

    for _ in range(100):
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0, 0)
        )
        await asyncio.sleep(0.05)

    print("🔓 解锁")
    await drone.action.arm()

    print("🛫 启动 Offboard")

    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("❌ Offboard失败:", e)
        return

    # ================= 获取状态（后台线程） =================
    current_pos = {"x": 0, "y": 0, "z": 0}
    current_yaw = 0

    async def telemetry_loop():
        nonlocal current_pos, current_yaw
        async for pos in drone.telemetry.position_velocity_ned():
            current_pos["x"] = pos.position.north_m
            current_pos["y"] = pos.position.east_m
            current_pos["z"] = pos.position.down_m

        async for att in drone.telemetry.attitude_euler():
            current_yaw = att.yaw_deg

    asyncio.create_task(telemetry_loop())

    # ================= 控制循环（固定频率！） =================
    print("🎯 开始飞行")

    t = 0
    dt = 0.05

    while True:

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z = wp[1], wp[2], wp[3]
        target_yaw = wp[4]

        # ================= PID =================
        vx = pid_x.update(target_x - current_pos["x"], dt)
        vy = pid_y.update(target_y - current_pos["y"], dt)
        vz = pid_z.update(target_z - current_pos["z"], dt)

        yaw_error = target_yaw - current_yaw
        yaw_rate = pid_yaw.update(yaw_error, dt)

        # 抗漂移
        vx *= 0.95
        vy *= 0.95

        print(f"[t={t:.2f}] pos=({current_pos['x']:.2f},{current_pos['y']:.2f},{current_pos['z']:.2f}) "
              f"cmd=({vx:.2f},{vy:.2f},{vz:.2f},{yaw_rate:.2f})")

        try:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(vx, vy, vz, yaw_rate)
            )
        except Exception as e:
            print("❌ 控制发送失败:", e)

        await asyncio.sleep(dt)
        t += dt

    # ================= 降落 =================
    print("🛬 降落中...")
    await drone.action.land()

    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            print("✅ 已落地")
            break

    print("🧹 清理")
    try:
        await drone.offboard.stop()
    except Exception as e:
        print("⚠️ Offboard stop失败:", e)

    await drone.action.disarm()
    print("🎉 完成")


if __name__ == "__main__":
    asyncio.run(run())