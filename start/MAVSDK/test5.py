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
        self.integral_sep_thresh = integral_sep_thresh

        self.integral = 0
        self.last_error = 0
        self.last_derivative = 0

    def update(self, error, dt):
        if abs(error) < self.integral_sep_thresh:
            self.integral += error * dt
            self.integral = max(min(self.integral, self.i_limit), -self.i_limit)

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
    for i in range(len(waypoints)-1, -1, -1):
        if waypoints[i][0] <= t:
            return waypoints[i]
    return waypoints[0] if waypoints else None


def get_current_velocity(velocity_profile, t):
    if not velocity_profile:
        return (0.0, 0.0, 0.0)
    for i in range(len(velocity_profile)-1):
        t1, vx1, vy1, vz1 = velocity_profile[i]
        t2, vx2, vy2, vz2 = velocity_profile[i+1]
        if t1 <= t <= t2:
            ratio = (t - t1) / (t2 - t1) if t2 != t1 else 0
            vx = vx1 + ratio * (vx2 - vx1)
            vy = vy1 + ratio * (vy2 - vy1)
            vz = vz1 + ratio * (vz2 - vz1)
            return (vx, vy, vz)
    return (velocity_profile[-1][1], velocity_profile[-1][2], velocity_profile[-1][3])


class LowPassFilter:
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

    connection_string = "serial:///dev/cu.usbserial-110:115200"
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

    # ================= PID 参数 =================
    # 水平通道：小增益，避免光流跳变影响
    pid_x = PID(kp=0.15, ki=0.02, kd=0.08, limit=0.5, i_limit=0.2, integral_sep_thresh=0.8)
    pid_y = PID(kp=0.15, ki=0.02, kd=0.08, limit=0.5, i_limit=0.2, integral_sep_thresh=0.8)
    # 高度通道：大幅提高增益，确保爬升能力
    pid_z = PID(kp=1.2, ki=0.15, kd=0.3, limit=1.5, i_limit=0.8, integral_sep_thresh=0.5)
    pid_yaw = PID(kp=0.6, ki=0.0, kd=0.03, limit=15, integral_sep_thresh=10)

    # ================= 轨迹加载 =================
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")
    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    waypoints_orig = []
    velocity_profile = []
    rows = list(csv.DictReader(io.StringIO(content)))
    for r in rows:
        t = float(r["t"])
        px = float(r["px"])
        py = float(r["py"])
        pz = -float(r["pz"])          # 转换为 NED Z（向下为正）
        yaw = float(r["yaw"])
        waypoints_orig.append((t, px, py, pz, yaw))
        vx = float(r["vx"])
        vy = float(r["vy"])
        vz = -float(r["vz"])
        velocity_profile.append((t, vx, vy, vz))

    # ================= 获取当前位置 =================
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
        print("❌ 无法获取当前位置")
        return
    print(f"📍 当前位置: x={current_pos['x']:.2f}, y={current_pos['y']:.2f}, z={current_pos['z']:.2f} (离地高度={-current_pos['z']:.2f}m)")

    # ================= 轨迹平移 =================
    first_wp = waypoints_orig[0]
    offset_x = current_pos["x"] - first_wp[1]
    offset_y = current_pos["y"] - first_wp[2]
    offset_z = current_pos["z"] - first_wp[3]
    waypoints = [(t, px+offset_x, py+offset_y, pz+offset_z, yaw) for t, px, py, pz, yaw in waypoints_orig]

    # ================= 准备 Offboard =================
    print("🚀 发送初始 setpoint")
    for _ in range(150):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.02)

    print("🔓 解锁")
    await drone.action.arm()

    print("🛫 启动 Offboard")
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print(f"⚠️ Offboard 启动失败: {e}，重试...")
        for _ in range(50):
            await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
            await asyncio.sleep(0.02)
        await drone.offboard.start()
        print("✅ Offboard 重试成功")

    # ================= 起飞爬升到安全高度 =================
    print("✈️ 正在起飞爬升到 1 米高度...")
    target_height = 1.0          # 目标离地高度（米）
    # 高度环 PID（临时）
    pid_takeoff_z = PID(kp=1.0, ki=0.1, kd=0.2, limit=1.2, i_limit=0.5, integral_sep_thresh=0.3)

    takeoff_start_z = current_pos["z"]
    stable_count = 0
    last_error_z = 0
    while True:
        # 获取最新高度
        async for pos in drone.telemetry.position_velocity_ned():
            current_z = pos.position.down_m
            break
        current_height = -current_z   # 离地高度（正数）
        error_height = target_height - current_height
        vz_cmd = pid_takeoff_z.update(-error_height, 0.05)   # 注意：vz 向下为正，上升需要负值
        vz_cmd = max(min(vz_cmd, -0.3), -1.2)   # 限制上升速度在 0.3~1.2 m/s
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, vz_cmd, 0))
        await asyncio.sleep(0.05)

        # 打印爬升状态
        if int(time.time() * 2) % 10 == 0:
            print(f"📈 爬升中: 当前高度={current_height:.2f}m, 目标={target_height:.2f}m, vz={vz_cmd:.2f}")

        if abs(error_height) < 0.1:
            stable_count += 1
            if stable_count >= 20:   # 稳定1秒
                print(f"✅ 已达到目标高度 {target_height:.2f}m，稳定，开始轨迹飞行")
                break
        else:
            stable_count = 0
        # 超时保护：30秒未达到则强制继续
        if time.time() - takeoff_start_z > 30:
            print("⚠️ 爬升超时，强制进入轨迹飞行")
            break

    # ================= 获取状态（后台任务 + 低通滤波） =================
    lpf_x = LowPassFilter(alpha=0.2)
    lpf_y = LowPassFilter(alpha=0.2)
    lpf_z = LowPassFilter(alpha=0.3)

    async def telemetry_loop():
        nonlocal current_pos, current_yaw
        async for pos in drone.telemetry.position_velocity_ned():
            raw_x = pos.position.north_m
            raw_y = pos.position.east_m
            raw_z = pos.position.down_m
            current_pos["x"] = lpf_x.update(raw_x)
            current_pos["y"] = lpf_y.update(raw_y)
            current_pos["z"] = lpf_z.update(raw_z)
        async for att in drone.telemetry.attitude_euler():
            current_yaw = att.yaw_deg

    asyncio.create_task(telemetry_loop())

    # ================= 轨迹跟踪控制循环 =================
    print("🎯 开始轨迹飞行")
    t = 0
    dt = 0.05
    last_wp_time = waypoints[-1][0]
    last_pos_x, last_pos_y, last_pos_z = current_pos["x"], current_pos["y"], current_pos["z"]
    jump_recovery_counter = 0
    pid_scale = 1.0
    last_print_t = 0

    while True:
        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break
        target_x, target_y, target_z, target_yaw = wp[1], wp[2], wp[3], wp[4]

        # 光流跳变检测
        delta_x = abs(current_pos["x"] - last_pos_x)
        delta_y = abs(current_pos["y"] - last_pos_y)
        delta_z = abs(current_pos["z"] - last_pos_z)
        is_jump = (delta_x > 0.5 or delta_y > 0.5 or delta_z > 0.5)

        if is_jump:
            err_x, err_y, err_z = 0.0, 0.0, 0.0
            pid_x.integral = pid_y.integral = pid_z.integral = 0
            jump_recovery_counter = 20
            pid_scale = 0.0
            last_pos_x, last_pos_y, last_pos_z = current_pos["x"], current_pos["y"], current_pos["z"]
        else:
            err_x = target_x - current_pos["x"]
            err_y = target_y - current_pos["y"]
            err_z = target_z - current_pos["z"]
            last_pos_x, last_pos_y, last_pos_z = current_pos["x"], current_pos["y"], current_pos["z"]
            if jump_recovery_counter > 0:
                jump_recovery_counter -= 1
                pid_scale = 0.5
            else:
                pid_scale = 1.0

        err_yaw = target_yaw - current_yaw

        ff_vx, ff_vy, ff_vz = get_current_velocity(velocity_profile, t)

        vx_pid = pid_x.update(err_x, dt) * pid_scale
        vy_pid = pid_y.update(err_y, dt) * pid_scale
        vz_pid = pid_z.update(err_z, dt) * pid_scale

        vx = ff_vx + vx_pid * 0.5
        vy = ff_vy + vy_pid * 0.5
        vz = ff_vz + vz_pid * 0.8

        vx = max(min(vx, 1.2), -1.2)
        vy = max(min(vy, 1.2), -1.2)
        vz = max(min(vz, 1.5), -1.5)
        yaw_rate = pid_yaw.update(err_yaw, dt)

        if t - last_print_t >= 0.5:
            print(f"[t={t:.2f}] pos=({current_pos['x']:.2f},{current_pos['y']:.2f},{current_pos['z']:.2f}) "
                  f"err=({err_x:.2f},{err_y:.2f},{err_z:.2f}) "
                  f"ff=({ff_vx:.2f},{ff_vy:.2f},{ff_vz:.2f}) pid=({vx_pid:.2f},{vy_pid:.2f},{vz_pid:.2f}) "
                  f"cmd=({vx:.2f},{vy:.2f},{vz:.2f},{yaw_rate:.2f})")
            last_print_t = t

        try:
            await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, yaw_rate))
        except Exception as e:
            print("❌ 控制发送失败:", e)

        await asyncio.sleep(dt)
        t += dt
        if t > last_wp_time + 0.1:
            break

    # ================= 降落 =================
    print("🏁 轨迹结束，准备降落...")
    # 悬停2秒
    for _ in range(40):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    # 速度稳定检测（超时5秒）
    stable_count = 0
    for _ in range(100):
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

    # 获取当前高度
    async for pos in drone.telemetry.position_velocity_ned():
        current_height = -pos.position.down_m   # 离地高度
        break

    if current_height < 0.3:
        print(f"📌 当前高度 {current_height:.2f}m < 0.3m，直接 disarm")
        await drone.action.disarm()
    else:
        print(f"🛬 开始降落 (当前高度 {current_height:.2f}m)...")
        await drone.action.land()
        async for state in drone.telemetry.landed_state():
            if state == LandedState.ON_GROUND:
                print("✅ 已落地")
                break

    print("🧹 清理")
    try:
        await drone.offboard.stop()
    except:
        pass
    await drone.action.disarm()
    print("🎉 完成")


if __name__ == "__main__":
    asyncio.run(run())