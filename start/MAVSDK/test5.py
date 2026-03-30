import asyncio
import csv
import io
import os
import math
import time

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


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
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(min(output, self.limit), -self.limit)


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


def get_current_waypoint(waypoints, t):
    if not waypoints:
        return None
    for i in range(len(waypoints) - 1):
        t1, px1, py1, pz1, yaw1 = waypoints[i]
        t2, px2, py2, pz2, yaw2 = waypoints[i + 1]
        if t1 <= t <= t2:
            if t2 == t1:
                return waypoints[i]
            ratio = (t - t1) / (t2 - t1)
            px = px1 + ratio * (px2 - px1)
            py = py1 + ratio * (py2 - py1)
            pz = pz1 + ratio * (pz2 - pz1)
            yaw = yaw1 + ratio * (yaw2 - yaw1)
            return (t, px, py, pz, yaw)
    return waypoints[-1]


def get_current_velocity(velocity_profile, t):
    if not velocity_profile:
        return (0.0, 0.0, 0.0)
    for i in range(len(velocity_profile) - 1):
        t1, vx1, vy1, vz1 = velocity_profile[i]
        t2, vx2, vy2, vz2 = velocity_profile[i + 1]
        if t1 <= t <= t2:
            if t2 == t1:
                return (vx1, vy1, vz1)
            ratio = (t - t1) / (t2 - t1)
            vx = vx1 + ratio * (vx2 - vx1)
            vy = vy1 + ratio * (vy2 - vy1)
            vz = vz1 + ratio * (vz2 - vz1)
            return (vx, vy, vz)
    return (velocity_profile[-1][1], velocity_profile[-1][2], velocity_profile[-1][3])


async def telemetry_updater(drone, current_state, running_flag):
    lpf_x = LowPassFilter(alpha=0.2)
    lpf_y = LowPassFilter(alpha=0.2)
    
    async def update_position():
        async for pos in drone.telemetry.position_velocity_ned():
            if not running_flag[0]:
                break
            current_state["x"] = lpf_x.update(pos.position.north_m)
            current_state["y"] = lpf_y.update(pos.position.east_m)
            current_state["z"] = pos.position.down_m
    
    async def update_altitude():
        async for pos in drone.telemetry.position():
            if not running_flag[0]:
                break
            current_state["rel_alt"] = pos.relative_altitude_m
    
    async def update_attitude():
        async for att in drone.telemetry.attitude_euler():
            if not running_flag[0]:
                break
            current_state["yaw"] = att.yaw_deg
    
    await asyncio.gather(update_position(), update_altitude(), update_attitude())


async def run():
    # connection_string = "serial:///dev/cu.usbserial-110:115200"
    connection_string = 'udpin://0.0.0.0:14540'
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

    # 初始化PID
    pid_x = PID(kp=1.0, ki=0.1, kd=0.2, limit=2.0, i_limit=0.5, integral_sep_thresh=0.5)
    pid_y = PID(kp=1.0, ki=0.1, kd=0.2, limit=2.0, i_limit=0.5, integral_sep_thresh=0.5)
    pid_z = PID(kp=1.5, ki=0.2, kd=0.5, limit=2.0, i_limit=1.0, integral_sep_thresh=0.3)
    pid_yaw = PID(kp=1.0, ki=0.0, kd=0.1, limit=30, integral_sep_thresh=10)

    # 加载轨迹
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")
    
    print(f"📂 加载轨迹文件: {csv_path}")
    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    waypoints_orig = []
    velocity_profile = []
    rows = list(csv.DictReader(io.StringIO(content)))
    
    for r in rows:
        t = float(r["t"])
        px = float(r["px"])
        py = float(r["py"])
        pz = float(r["pz"])
        yaw = float(r["yaw"])
        waypoints_orig.append((t, px, py, pz, yaw))
        vx = float(r["vx"])
        vy = float(r["vy"])
        vz = float(r["vz"])
        velocity_profile.append((t, vx, vy, vz))

    print(f"📊 加载了 {len(waypoints_orig)} 个航点")
    print(f"   轨迹时长: {waypoints_orig[-1][0]:.2f}秒")

    # ========== 关键修改：带激光测距光流无需等待，直接起飞 ==========
    print("📡 带激光测距光流模式：跳过等待，直接准备起飞")
    print("   激光测距会在起飞后自动提供高度数据")

    # 获取初始位置
    print("📍 获取初始位置...")
    current_pos = {"x": 0.0, "y": 0.0, "z": 0.0}
    async for pos in drone.telemetry.position_velocity_ned():
        current_pos["x"] = pos.position.north_m
        current_pos["y"] = pos.position.east_m
        current_pos["z"] = pos.position.down_m
        break
    
    first_wp = waypoints_orig[0]
    offset_x = current_pos["x"] - first_wp[1]
    offset_y = current_pos["y"] - first_wp[2]
    waypoints = [(t, px + offset_x, py + offset_y, pz, yaw) for t, px, py, pz, yaw in waypoints_orig]
    
    print(f"   初始位置: X={current_pos['x']:.2f}m, Y={current_pos['y']:.2f}m")

    # 启动遥测更新
    current_state = {
        "x": current_pos["x"], "y": current_pos["y"], "z": current_pos["z"],
        "rel_alt": 0.0, "yaw": 0.0
    }
    running_flag = [True]
    telemetry_task = asyncio.create_task(telemetry_updater(drone, current_state, running_flag))
    await asyncio.sleep(0.5)

    # ========== 带激光测距光流专用起飞流程 ==========
    print("\n" + "="*50)
    print("🚁 带激光测距光流起飞流程")
    print("="*50)
    
    # 步骤1: 发送初始setpoint
    print("步骤1: 发送初始setpoint...")
    for _ in range(100):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.1, 0))
        await asyncio.sleep(0.02)

    # 步骤2: 解锁
    print("步骤2: 解锁...")
    try:
        await drone.action.arm()
        print("   ✅ 解锁成功")
    except Exception as e:
        print(f"   ❌ 解锁失败: {e}")
        running_flag[0] = False
        return

    # 步骤3: 起飞
    print("步骤3: 起飞到1米...")
    try:
        await drone.action.takeoff()
        print("   ✅ takeoff命令已发送")
    except Exception as e:
        print(f"   ⚠️ takeoff失败: {e}")

    # 等待起飞完成（激光测距提供准确高度）
    print("   等待起飞到0.8米以上...")
    takeoff_start = time.time()
    takeoff_success = False
    last_alt = 0
    stuck_count = 0
    
    while time.time() - takeoff_start < 20.0:
        current_alt = current_state.get("rel_alt", 0)
        
        # 检测是否卡住
        if abs(current_alt - last_alt) < 0.01:
            stuck_count += 1
        else:
            stuck_count = 0
        last_alt = current_alt
        
        # 卡住时手动上升
        if stuck_count > 30 and current_alt < 0.3:
            print(f"   ⚠️ 高度无变化，尝试手动上升...")
            for _ in range(50):
                await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -1.0, 0))
                await asyncio.sleep(0.05)
            stuck_count = 0
        
        if current_alt >= 0.8:
            print(f"   ✅ 已达到起飞高度: {current_alt:.2f}m")
            takeoff_success = True
            break
        
        if int(time.time() - takeoff_start) % 2 == 0:
            print(f"   当前高度: {current_alt:.2f}m")
        
        await asyncio.sleep(0.1)
    
    if not takeoff_success:
        print("❌ 起飞失败")
        print("   请检查：")
        print("   1. QGC查看LOCAL_POSITION_NED的Z值")
        print("   2. 激光测距是否对准地面")
        print("   3. 飞控参数EKF2_HGT_MODE=2")
        await drone.action.land()
        running_flag[0] = False
        return

    # 悬停稳定
    print("\n步骤4: 悬停稳定...")
    for i in range(40):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        if i % 10 == 0:
            print(f"   高度: {current_state.get('rel_alt', 0):.2f}m")
        await asyncio.sleep(0.05)

    # 启动Offboard
    print("\n步骤5: 启动Offboard模式...")
    try:
        await drone.offboard.start()
        print("   ✅ Offboard启动成功")
    except OffboardError as e:
        print(f"   ⚠️ Offboard启动失败: {e}")

    # 执行轨迹飞行
    print("\n🎯 开始轨迹飞行...")
    t = 0.0
    dt = 0.05
    last_wp_time = waypoints[-1][0]
    start_time = time.time()
    timeout = 40
    
    pid_x.integral = 0
    pid_y.integral = 0
    pid_z.integral = 0
    last_status_print = 0
    
    while t <= last_wp_time:
        if time.time() - start_time > timeout:
            print("⚠️ 飞行超时")
            break
        
        wp = get_current_waypoint(waypoints, t)
        if wp is None:
            break
        
        target_x, target_y, target_z, target_yaw = wp[1], wp[2], wp[3], wp[4]
        ff_vx, ff_vy, ff_vz = get_current_velocity(velocity_profile, t)
        
        err_x = target_x - current_state["x"]
        err_y = target_y - current_state["y"]
        err_z = target_z - current_state["rel_alt"]
        
        vx_pos = pid_x.update(err_x, dt)
        vy_pos = pid_y.update(err_y, dt)
        vz_pos = pid_z.update(err_z, dt)
        
        vx_cmd = ff_vx * 0.5 + vx_pos * 0.5
        vy_cmd = ff_vy * 0.5 + vy_pos * 0.5
        vz_cmd = ff_vz * 0.3 + vz_pos * 0.7
        
        vx_cmd = max(min(vx_cmd, 2.0), -2.0)
        vy_cmd = max(min(vy_cmd, 2.0), -2.0)
        vz_cmd = max(min(vz_cmd, 1.5), -1.5)
        
        yaw_error = target_yaw - current_state["yaw"]
        while yaw_error > 180:
            yaw_error -= 360
        while yaw_error < -180:
            yaw_error += 360
        yaw_rate = pid_yaw.update(yaw_error, dt)
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx_cmd, vy_cmd, vz_cmd, yaw_rate))
        
        if time.time() - last_status_print >= 2.0:
            print(f"[t={t:.1f}] 当前=({current_state['x']:.2f}, {current_state['y']:.2f}, {current_state['rel_alt']:.2f}) "
                  f"目标=({target_x:.2f}, {target_y:.2f}, {target_z:.2f})")
            last_status_print = time.time()
        
        await asyncio.sleep(dt)
        t += dt

    print("\n🏁 轨迹完成")
    
    # 停止遥测
    running_flag[0] = False
    try:
        await asyncio.wait_for(telemetry_task, timeout=1.0)
    except:
        pass

    # 降落
    print("\n🛬 降落...")
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)
    
    descent_start = time.time()
    while time.time() - descent_start < 10.0:
        current_alt = current_state.get("rel_alt", 0)
        if current_alt < 0.3:
            break
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.3, 0))
        await asyncio.sleep(0.05)
    
    try:
        await drone.offboard.stop()
    except:
        pass
    
    await drone.action.land()
    
    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            print("✅ 已落地")
            break
        await asyncio.sleep(0.1)

    await drone.action.disarm()
    print("\n🎉 任务完成")


if __name__ == "__main__":
    asyncio.run(run())