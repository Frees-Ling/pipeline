import asyncio
import csv
import io
import os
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

    # ================= PID 参数（大幅降低增益，实现平稳飞行） =================
    # 水平通道：降低比例、积分、微分，输出限幅也减小
    pid_x = PID(kp=0.3, ki=0.02, kd=0.2, limit=0.8, i_limit=0.3)
    pid_y = PID(kp=0.3, ki=0.02, kd=0.2, limit=0.8, i_limit=0.3)
    # 高度通道：同样降低增益，避免激烈爬升/下降
    pid_z = PID(kp=0.5, ki=0.01, kd=0.2, limit=0.5, i_limit=0.2)
    # 偏航通道：降低比例和微分，使偏航调整更缓慢
    pid_yaw = PID(1.0, 0.0, 0.1, limit=30)   # 限幅30°/s

    # ================= 轨迹加载 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    waypoints_orig = [
        (
            float(r["t"]),
            float(r["px"]),
            float(r["py"]),
            -float(r["pz"]),        # 取负使坐标系统一（向下为正，但轨迹中pz可能是向上为正）
            float(r["yaw"]),
        )
        for r in csv.DictReader(io.StringIO(content))
    ]

    # ================= 获取当前无人机位置（用于平移轨迹） =================
    print("📍 获取当前位置...")
    # 等待有有效的本地位置数据
    current_pos = {"x": 0, "y": 0, "z": 0}
    current_yaw = 0
    got_position = False

    async for pos in drone.telemetry.position_velocity_ned():
        current_pos["x"] = pos.position.north_m
        current_pos["y"] = pos.position.east_m
        current_pos["z"] = pos.position.down_m
        got_position = True
        break

    # 如果没有立即获取到，等待一小段时间再尝试
    if not got_position:
        print("⏳ 等待位置数据...")
        await asyncio.sleep(1)
        async for pos in drone.telemetry.position_velocity_ned():
            current_pos["x"] = pos.position.north_m
            current_pos["y"] = pos.position.east_m
            current_pos["z"] = pos.position.down_m
            got_position = True
            break

    if not got_position:
        print("❌ 无法获取当前位置，退出")
        return

    print(f"📍 当前位置: x={current_pos['x']:.2f}, y={current_pos['y']:.2f}, z={current_pos['z']:.2f}")

    # ================= 轨迹平移：使第一个航点与当前位置重合 =================
    first_wp = waypoints_orig[0]
    offset_x = current_pos["x"] - first_wp[1]
    offset_y = current_pos["y"] - first_wp[2]
    offset_z = current_pos["z"] - first_wp[3]

    waypoints = []
    for wp in waypoints_orig:
        t, px, py, pz, yaw = wp
        waypoints.append((t, px + offset_x, py + offset_y, pz + offset_z, yaw))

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

    # ================= 获取状态（后台任务） =================
    # 注意：current_pos 和 current_yaw 会在 telemetry_loop 中更新
    # 但我们已经有了初始位置，所以不用等待

    async def telemetry_loop():
        nonlocal current_pos, current_yaw
        async for pos in drone.telemetry.position_velocity_ned():
            current_pos["x"] = pos.position.north_m
            current_pos["y"] = pos.position.east_m
            current_pos["z"] = pos.position.down_m

        async for att in drone.telemetry.attitude_euler():
            current_yaw = att.yaw_deg

    asyncio.create_task(telemetry_loop())

    # ================= 控制循环（固定频率） =================
    print("🎯 开始飞行")

    t = 0
    dt = 0.05

    # 初始化 PID 的 last_error 为 0（因为初始误差已通过平移消除）
    pid_x.last_error = 0
    pid_y.last_error = 0
    pid_z.last_error = 0
    pid_yaw.last_error = 0

    # 可选：将积分也清零
    pid_x.integral = 0
    pid_y.integral = 0
    pid_z.integral = 0
    pid_yaw.integral = 0

    while True:

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z, target_yaw = wp[1], wp[2], wp[3], wp[4]

        # 计算位置误差（目标位置 - 当前位置）
        err_x = target_x - current_pos["x"]
        err_y = target_y - current_pos["y"]
        err_z = target_z - current_pos["z"]
        err_yaw = target_yaw - current_yaw

        # ================= PID 计算速度指令 =================
        vx = pid_x.update(err_x, dt)
        vy = pid_y.update(err_y, dt)
        vz = pid_z.update(err_z, dt)
        yaw_rate = pid_yaw.update(err_yaw, dt)

        # 抗漂移：轻微阻尼（可选，这里减小阻尼系数，因为增益已经很低）
        # vx *= 0.98
        # vy *= 0.98

        print(f"[t={t:.2f}] pos=({current_pos['x']:.2f},{current_pos['y']:.2f},{current_pos['z']:.2f}) "
              f"err=({err_x:.2f},{err_y:.2f},{err_z:.2f}) cmd=({vx:.2f},{vy:.2f},{vz:.2f},{yaw_rate:.2f})")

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