import asyncio
import csv
import io
import os
import math
import time

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ================= PID 控制器（带积分限幅和积分分离） =================
class PID:
    def __init__(self, kp, ki, kd, limit=2.0, i_limit=1.0, integral_sep_thresh=0.5):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.limit = limit
        self.i_limit = i_limit
        self.integral_sep_thresh = integral_sep_thresh  # 误差大于此值时停止积分

        self.integral = 0
        self.last_error = 0
        self.last_derivative = 0

    def update(self, error, dt):
        # 积分分离：误差过大时不再累积积分，防止饱和
        if abs(error) < self.integral_sep_thresh:
            self.integral += error * dt
            self.integral = max(min(self.integral, self.i_limit), -self.i_limit)
        else:
            # 误差过大，只保持当前积分，不继续累加
            pass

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


class LowPassFilter:
    """一阶低通滤波器，用于平滑位置反馈"""
    def __init__(self, alpha=0.2):
        self.alpha = alpha
        self.value = None

    def update(self, new_value):
        if self.value is None:
            self.value = new_value
        else:
            self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value


# ================= 主程序 =================
async def run():

    # connection_string = 'udp://:14540'
    # connection_string = 'serial:///dev/ttyUSB0:115200'
    connection_string = "serial:///dev/cu.usbserial-110:115200"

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

    # ================= PID 参数（提高高度响应） =================
    # 水平通道：小增益，避免对光流跳变过度反应
    pid_x = PID(kp=0.15, ki=0.02, kd=0.08, limit=0.5, i_limit=0.2, integral_sep_thresh=0.8)
    pid_y = PID(kp=0.15, ki=0.02, kd=0.08, limit=0.5, i_limit=0.2, integral_sep_thresh=0.8)
    # 高度通道：提高增益和限幅，确保能够爬升
    pid_z = PID(kp=0.9, ki=0.12, kd=0.2, limit=1.2, i_limit=0.5, integral_sep_thresh=0.5)
    # 偏航通道
    pid_yaw = PID(kp=0.6, ki=0.0, kd=0.03, limit=15, integral_sep_thresh=10)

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

    # ================= 起飞前强制离地检测 =================
    print("✈️ 正在起飞...")
    takeoff_start_z = current_pos["z"]
    takeoff_attempts = 0
    while True:
        # 发送中等上升速度
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.5, 0))
        await asyncio.sleep(0.1)
        # 获取最新高度
        async for pos in drone.telemetry.position_velocity_ned():
            current_height = pos.position.down_m
            break
        if current_height - takeoff_start_z < -0.3:  # 上升超过 0.3 米
            print("✅ 已离地，开始轨迹跟踪")
            break
        takeoff_attempts += 1
        if takeoff_attempts > 100:  # 10 秒仍未离地，报错退出
            print("❌ 起飞失败，无人机未离地，请检查动力或光流数据")
            await drone.action.land()
            return

    # ================= 获取状态（后台任务） =================
    # 为位置反馈添加低通滤波器
    lpf_x = LowPassFilter(alpha=0.2)
    lpf_y = LowPassFilter(alpha=0.2)
    lpf_z = LowPassFilter(alpha=0.3)   # 高度滤波稍强

    async def telemetry_loop():
        nonlocal current_pos, current_yaw
        async for pos in drone.telemetry.position_velocity_ned():
            # 对原始位置进行低通滤波，抑制光流跳变
            raw_x = pos.position.north_m
            raw_y = pos.position.east_m
            raw_z = pos.position.down_m

            current_pos["x"] = lpf_x.update(raw_x)
            current_pos["y"] = lpf_y.update(raw_y)
            current_pos["z"] = lpf_z.update(raw_z)

        async for att in drone.telemetry.attitude_euler():
            current_yaw = att.yaw_deg

    asyncio.create_task(telemetry_loop())

    # ================= 控制循环（固定频率） =================
    print("🎯 开始飞行")

    t = 0
    dt = 0.05

    # 初始化 PID 状态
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

    # 异常跳变检测变量
    last_pos_x = current_pos["x"]
    last_pos_y = current_pos["y"]
    last_pos_z = current_pos["z"]
    jump_recovery_counter = 0  # 跳变后恢复计数器
    pid_scale = 1.0            # PID 修正系数，跳变时临时降低

    # 打印时间戳控制
    last_print_t = 0

    while True:

        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break

        target_x, target_y, target_z, target_yaw = wp[1], wp[2], wp[3], wp[4]

        # 检测位置异常跳变（光流突变）
        delta_x = abs(current_pos["x"] - last_pos_x)
        delta_y = abs(current_pos["y"] - last_pos_y)
        delta_z = abs(current_pos["z"] - last_pos_z)
        is_jump = (delta_x > 0.5 or delta_y > 0.5 or delta_z > 0.5)

        if is_jump:
            # 发生跳变，暂时使用纯前馈，并降低 PID 权重
            err_x = 0.0
            err_y = 0.0
            err_z = 0.0
            # 重置积分
            pid_x.integral = 0
            pid_y.integral = 0
            pid_z.integral = 0
            # 设置恢复计数器（持续 1 秒，即 20 个周期）
            jump_recovery_counter = 20
            pid_scale = 0.0
            # 更新上一次位置
            last_pos_x = current_pos["x"]
            last_pos_y = current_pos["y"]
            last_pos_z = current_pos["z"]
        else:
            # 正常情况，计算位置误差
            err_x = target_x - current_pos["x"]
            err_y = target_y - current_pos["y"]
            err_z = target_z - current_pos["z"]
            last_pos_x = current_pos["x"]
            last_pos_y = current_pos["y"]
            last_pos_z = current_pos["z"]
            # 恢复 PID 修正系数
            if jump_recovery_counter > 0:
                jump_recovery_counter -= 1
                pid_scale = 0.5  # 逐步恢复
            else:
                pid_scale = 1.0

        err_yaw = target_yaw - current_yaw

        # 前馈速度
        ff_vx, ff_vy, ff_vz = get_current_velocity(velocity_profile, t)

        # PID 输出（误差控制）
        vx_pid = pid_x.update(err_x, dt) * pid_scale
        vy_pid = pid_y.update(err_y, dt) * pid_scale
        vz_pid = pid_z.update(err_z, dt) * pid_scale

        # 最终指令 = 前馈 + PID（前馈占主导）
        vx = ff_vx + vx_pid * 0.5
        vy = ff_vy + vy_pid * 0.5
        vz = ff_vz + vz_pid * 0.8   # 高度修正提高权重

        # 限幅（防止超出飞行器能力）
        vx = max(min(vx, 1.2), -1.2)
        vy = max(min(vy, 1.2), -1.2)
        vz = max(min(vz, 1.5), -1.5)

        yaw_rate = pid_yaw.update(err_yaw, dt)

        # 每 0.5 秒打印一次调试信息
        if t - last_print_t >= 0.5:
            print(f"[t={t:.2f}] pos=({current_pos['x']:.2f},{current_pos['y']:.2f},{current_pos['z']:.2f}) "
                  f"err=({err_x:.2f},{err_y:.2f},{err_z:.2f}) "
                  f"ff=({ff_vx:.2f},{ff_vy:.2f},{ff_vz:.2f}) pid=({vx_pid:.2f},{vy_pid:.2f},{vz_pid:.2f}) "
                  f"cmd=({vx:.2f},{vy:.2f},{vz:.2f},{yaw_rate:.2f})")
            last_print_t = t

        try:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(vx, vy, vz, yaw_rate)
            )
        except Exception as e:
            print("❌ 控制发送失败:", e)

        await asyncio.sleep(dt)
        t += dt

        # 如果当前时间已超过轨迹结束时间，提前退出循环
        if t > last_wp_time + 0.1:
            break

    # ================= 轨迹结束，悬停稳定再降落 =================
    print("🏁 轨迹结束，准备降落...")

    # 发送零速度指令，让飞机悬停
    for _ in range(40):  # 悬停约 2 秒
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    # 等待水平速度接近零，设置超时（最多 5 秒）
    stable_count = 0
    max_wait_cycles = 100  # 5 秒
    for _ in range(max_wait_cycles):
        async for vel in drone.telemetry.position_velocity_ned():
            vx_curr = vel.velocity.north_m_s
            vy_curr = vel.velocity.east_m_s
            vz_curr = vel.velocity.down_m_s
            if abs(vx_curr) < 0.15 and abs(vy_curr) < 0.15 and abs(vz_curr) < 0.2:
                stable_count += 1
            else:
                stable_count = 0
            break
        if stable_count >= 10:
            print("✅ 速度稳定，开始降落")
            break
        await asyncio.sleep(0.05)
    else:
        print("⚠️ 速度稳定超时，强制降落")

    # 获取当前高度，决定是降落还是直接 disarm
    async for pos in drone.telemetry.position_velocity_ned():
        current_height = pos.position.down_m
        break

    if current_height < 0.3:
        print("📌 高度很低，直接 disarm")
        await drone.action.disarm()
    else:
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