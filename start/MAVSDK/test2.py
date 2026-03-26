import asyncio
import csv
import io
import os
import time
import math

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState

# connection_string = 'udp://:14540'
# connection_string = 'serial:///dev/ttyUSB0:115200'
connection_string = "serial:///dev/cu.usbserial-110:115200"

# ================= PID 控制器 =================
class PID:
    def __init__(self, kp, ki, kd, integral_limit=1.0, output_limit=3.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.prev_error = 0.0

        self.integral_limit = integral_limit
        self.output_limit = output_limit

    def update(self, error, dt):
        # 积分
        self.integral += error * dt
        self.integral = max(min(self.integral, self.integral_limit), -self.integral_limit)

        # 微分
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error

        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(min(output, self.output_limit), -self.output_limit)


# ================= 工具函数 =================
def get_current_waypoint(waypoints, t_now):
    return next((wp for wp in waypoints if t_now <= wp[0]), None)


def wrap_angle(angle):
    while angle > 180:
        angle -= 360
    while angle < -180:
        angle += 360
    return angle


# ================= 全局状态 =================
current_pos = {"x": 0, "y": 0, "z": 0}
current_yaw = 0.0


# ================= 后台Telemetry =================
async def telemetry_task(drone):
    global current_pos, current_yaw

    async def pos_loop():
        async for pos in drone.telemetry.position_velocity_ned():
            current_pos["x"] = pos.position.north_m
            current_pos["y"] = pos.position.east_m
            current_pos["z"] = pos.position.down_m

    async def yaw_loop():
        async for att in drone.telemetry.attitude_euler():
            current_yaw = att.yaw_deg

    await asyncio.gather(pos_loop(), yaw_loop())


# ================= 主程序 =================
async def run():
    drone = System()

    print("🔌 连接飞控中...")
    try:
        await drone.connect(system_address=connection_string)
    except Exception as e:
        print("❌ 连接失败:", e)
        return

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 飞控已连接")
            break

    print("🧠 等待飞控自检...")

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
    pid_x = PID(1.2, 0.0, 0.4)
    pid_y = PID(1.2, 0.0, 0.4)
    pid_z = PID(1.0, 0.0, 0.3, output_limit=1.5)
    pid_yaw = PID(0.8, 0.0, 0.2, output_limit=30)

    # ================= 读取轨迹 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    if not os.path.exists(csv_path):
        print("❌ 未找到CSV轨迹文件")
        return

    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        waypoints = [
            (
                float(r["t"]),
                float(r["px"]),
                float(r["py"]),
                -float(r["pz"]),
                float(r["yaw"]),
                int(r["mode"])
            )
            for r in reader
        ]

    print("📡 发送初始 setpoint")

    for _ in range(100):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    print("🔓 解锁")
    await drone.action.arm()

    print("🚀 启动 Offboard")
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("❌ Offboard失败:", e)
        return

    # ✅ 启动 telemetry 后台线程
    asyncio.create_task(telemetry_task(drone))
    await asyncio.sleep(1)

    # ================= 控制循环 =================
    print("🎯 开始飞行")

    t = 0.0
    dt = 0.05
    total_time = waypoints[-1][0]

    while t <= total_time:

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z, target_yaw, mode = wp[1:]

        curr_x = current_pos["x"]
        curr_y = current_pos["y"]
        curr_z = current_pos["z"]

        # ================= PID =================
        vx = pid_x.update(target_x - curr_x, dt)
        vy = pid_y.update(target_y - curr_y, dt)
        vz = pid_z.update(target_z - curr_z, dt)

        yaw_error = wrap_angle(target_yaw - current_yaw)
        vyaw = pid_yaw.update(yaw_error, dt)

        # 抗漂移
        vx *= 0.95
        vy *= 0.95

        try:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(vx, vy, vz, current_yaw + vyaw)
            )
        except Exception as e:
            print("❌ 控制失败:", e)

        print(f"[t={t:.2f}] pos=({curr_x:.2f},{curr_y:.2f},{curr_z:.2f},{current_yaw:.1f}) "
              f"cmd=({vx:.2f},{vy:.2f},{vz:.2f},{vyaw:.2f})")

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