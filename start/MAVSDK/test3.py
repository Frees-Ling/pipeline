import asyncio
import csv
import io
import os
import math
import time

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ================= PID 控制器（带积分限幅） =================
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
    """返回当前时间对应的航点（时间小于等于t的最后一个）"""
    for i in range(len(waypoints)-1, -1, -1):
        if waypoints[i][0] <= t:
            return waypoints[i]
    return waypoints[0] if waypoints else None


def get_current_velocity(velocity_profile, t):
    """根据时间线性插值得到期望速度"""
    if not velocity_profile:
        return (0.0, 0.0, 0.0)
    # 找到时间区间
    for i in range(len(velocity_profile)-1):
        t1, vx1, vy1, vz1 = velocity_profile[i]
        t2, vx2, vy2, vz2 = velocity_profile[i+1]
        if t1 <= t <= t2:
            ratio = (t - t1) / (t2 - t1) if t2 != t1 else 0
            vx = vx1 + ratio * (vx2 - vx1)
            vy = vy1 + ratio * (vy2 - vy1)
            vz = vz1 + ratio * (vz2 - vz1)
            return (vx, vy, vz)
    # 超出范围，返回最后一个
    return (velocity_profile[-1][1], velocity_profile[-1][2], velocity_profile[-1][3])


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

    # print("🧠 等待自检...")

    # async for health in drone.telemetry.health():
    #     print("Health:", health)

    #     if (
    #         health.is_gyrometer_calibration_ok and
    #         health.is_accelerometer_calibration_ok and
    #         health.is_local_position_ok
    #     ):
    #         print("✅ 自检通过")
    #         break

    #     await asyncio.sleep(0.5)

    # ================= PID 参数（增强高度响应，保持水平平稳） =================
    # 水平通道：适中增益，平稳前进
    pid_x = PID(kp=0.35, ki=0.04, kd=0.15, limit=0.8, i_limit=0.4)
    pid_y = PID(kp=0.35, ki=0.04, kd=0.15, limit=0.8, i_limit=0.4)
    # 高度通道：大幅提高增益和限幅，确保快速爬升
    pid_z = PID(kp=0.9, ki=0.12, kd=0.25, limit=1.0, i_limit=0.5)
    # 偏航通道：温和调整
    pid_yaw = PID(0.8, 0.0, 0.05, limit=20)

    # ================= 轨迹加载 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    # 读取轨迹（包含速度字段）
    waypoints_orig = []
    velocity_profile = []   # 用于前馈的时间-速度序列
    rows = list(csv.DictReader(io.StringIO(content)))
    for r in rows:
        t = float(r["t"])
        px = float(r["px"])
        py = float(r["py"])
        pz = -float(r["pz"])        # 转换为 NED Z（向下为正）
        yaw = float(r["yaw"])
        waypoints_orig.append((t, px, py, pz, yaw))
        # 速度（NED坐标系）
        vx = float(r["vx"])
        vy = float(r["vy"])
        vz = -float(r["vz"])        # 因为 vz 原本是向上为正，转换为 NED 需取负
        velocity_profile.append((t, vx, vy, vz))

    # ================= 获取当前无人机位置（用于平移轨迹） =================
    print("📍 获取当前位置...")
    current_pos = {"x": 0, "y": 0, "z": 0}
    current_yaw = 0
    got_position = False

    async for pos in drone.telemetry.position_velocity_ned():
        current_pos["x"] = pos.position.north_m
        current_pos["y"] = pos.position.east_m
        current_pos["z"] = pos.position.down_m
        got_position = True
        break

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

    # 速度前馈不变（平移不影响速度）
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

    # 初始化 PID 的 last_error 和 integral 为 0
    pid_x.last_error = 0
    pid_y.last_error = 0
    pid_z.last_error = 0
    pid_yaw.last_error = 0
    pid_x.integral = 0
    pid_y.integral = 0
    pid_z.integral = 0
    pid_yaw.integral = 0

    # 记录轨迹结束时间（最后一个航点的时间）
    last_wp_time = waypoints[-1][0]

    while True:

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z, target_yaw = wp[1], wp[2], wp[3], wp[4]

        # 位置误差
        err_x = target_x - current_pos["x"]
        err_y = target_y - current_pos["y"]
        err_z = target_z - current_pos["z"]
        err_yaw = target_yaw - current_yaw

        # 前馈速度
        ff_vx, ff_vy, ff_vz = get_current_velocity(velocity_profile, t)

        # PID 输出（误差控制）
        vx_pid = pid_x.update(err_x, dt)
        vy_pid = pid_y.update(err_y, dt)
        vz_pid = pid_z.update(err_z, dt)

        # 最终指令 = 前馈 + PID
        vx = ff_vx + vx_pid
        vy = ff_vy + vy_pid
        vz = ff_vz + vz_pid

        # 限幅（防止超出飞行器能力）
        vx = max(min(vx, 1.2), -1.2)
        vy = max(min(vy, 1.2), -1.2)
        vz = max(min(vz, 1.2), -1.2)

        yaw_rate = pid_yaw.update(err_yaw, dt)

        print(f"[t={t:.2f}] pos=({current_pos['x']:.2f},{current_pos['y']:.2f},{current_pos['z']:.2f}) "
              f"err=({err_x:.2f},{err_y:.2f},{err_z:.2f}) "
              f"ff=({ff_vx:.2f},{ff_vy:.2f},{ff_vz:.2f}) pid=({vx_pid:.2f},{vy_pid:.2f},{vz_pid:.2f}) "
              f"cmd=({vx:.2f},{vy:.2f},{vz:.2f},{yaw_rate:.2f})")

        try:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(vx, vy, vz, yaw_rate)
            )
        except Exception as e:
            print("❌ 控制发送失败:", e)

        await asyncio.sleep(dt)
        t += dt

        # 如果当前时间已超过轨迹结束时间，提前退出循环（后续进入降落）
        if t > last_wp_time + 0.1:   # 加一点余量
            break

    # ================= 轨迹结束，悬停稳定再降落 =================
    print("🏁 轨迹结束，准备降落...")

    # 发送零速度指令，让飞机悬停
    for _ in range(80):  # 悬停约4秒
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    # 等待水平速度接近零，同时高度变化很小
    stable_count = 0
    for _ in range(50):
        async for vel in drone.telemetry.position_velocity_ned():
            vx_curr = vel.velocity.north_m_s
            vy_curr = vel.velocity.east_m_s
            vz_curr = vel.velocity.down_m_s
            if abs(vx_curr) < 0.1 and abs(vy_curr) < 0.1 and abs(vz_curr) < 0.2:
                stable_count += 1
            else:
                stable_count = 0
            break
        if stable_count >= 10:
            break
        await asyncio.sleep(0.1)

    print("🛬 开始降落...")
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