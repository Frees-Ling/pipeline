import asyncio
import csv
import io
import os
import anyio
import math
import time

from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState

connection_string = 'serial:///dev/ttyUSB0:115200'

# ================= PID 控制器 =================
class PID:
    def __init__(self, kp, ki, kd, limit=1.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit

        self.integral = 0
        self.last_error = 0

    def update(self, error, dt):
        self.integral += error * dt

        # 抗积分饱和
        self.integral = max(min(self.integral, self.limit), -self.limit)

        derivative = (error - self.last_error) / dt if dt > 0 else 0
        self.last_error = error

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        # 限幅
        return max(min(output, self.limit), -self.limit)


# ================= 工具函数 =================
def get_current_waypoint(waypoints, t):
    return next((wp for wp in waypoints if t <= wp[0]), None)


# ================= 主程序 =================
async def run():
    drone = System()

    print("🔌 连接飞控中...")
    try:
        await drone.connect(system_address=connection_string)
    except Exception as e:
        print("❌ 串口连接失败:", e)
        return

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 飞控已连接")
            break

    print("🧠 等待飞控自检通过...")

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

    # ================= PID 初始化 =================
    pid_x = PID(0.8, 0.0, 0.3, limit=1.5)
    pid_y = PID(0.8, 0.0, 0.3, limit=1.5)
    pid_z = PID(1.0, 0.0, 0.4, limit=1.0)
    pid_yaw = PID(1.0, 0.0, 0.2, limit=30)

    # ================= 读取轨迹 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    async with await anyio.open_file(csv_path, "r") as f:
        content = await f.read()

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

    for _ in range(50):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.1)

    print("🔓 解锁")
    await drone.action.arm()

    print("🛫 启动 Offboard")

    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("❌ Offboard失败:", e)
        return

    # ================= 控制循环 =================
    print("🎯 开始任务")

    t = 0
    dt = 0.1

    async for pos in drone.telemetry.position_velocity_ned():

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z = wp[1], wp[2], wp[3]
        target_yaw = wp[4]

        current_x = pos.position.north_m
        current_y = pos.position.east_m
        current_z = pos.position.down_m

        # ================= PID =================
        vx = pid_x.update(target_x - current_x, dt)
        vy = pid_y.update(target_y - current_y, dt)
        vz = pid_z.update(target_z - current_z, dt)
        yaw_rate = pid_yaw.update(target_yaw, dt)

        # ================= 抗漂移优化 =================
        vx *= 0.9
        vy *= 0.9

        print(f"[t={t:.1f}] pos=({current_x:.2f},{current_y:.2f},{current_z:.2f}) "
              f"cmd=({vx:.2f},{vy:.2f},{vz:.2f})")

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

    print("🧹 清理 Offboard")

    try:
        await drone.offboard.stop()
    except Exception as e:
        print("⚠️ Offboard stop失败:", e)

    await drone.action.disarm()
    print("🎉 完成任务")


if __name__ == "__main__":
    asyncio.run(run())