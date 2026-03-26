import asyncio
import csv
import io
import os
import time

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState

connection_string = 'serial:///dev/ttyUSB0:115200'  # 请根据实际串口配置修改

# =================== PID 控制器类 ===================
class PID:
    def __init__(self, kp, ki, kd, integral_limit=1.0, output_limit=5.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.prev_error = 0.0
        self.integral_limit = integral_limit
        self.output_limit = output_limit

    def update(self, error, dt):
        # 积分累加并限幅
        self.integral += error * dt
        if self.integral > self.integral_limit:
            self.integral = self.integral_limit
        elif self.integral < -self.integral_limit:
            self.integral = -self.integral_limit

        # 计算微分（可加简单滤波）
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0

        # PID 输出
        output = self.kp * error + self.ki * self.integral + self.kd * derivative

        # 输出限幅，避免过冲
        if output > self.output_limit:
            output = self.output_limit
        elif output < -self.output_limit:
            output = -self.output_limit

        self.prev_error = error
        return output


# 获取当前时间对应的轨迹点
def get_current_waypoint(waypoints, t_now):
    return next((wp for wp in waypoints if t_now <= wp[0]), None)


async def run():
    print("🔌 连接飞控中...")
    drone = System()
    try:
        await drone.connect(system_address=connection_string)
    except Exception as e:
        print(f"❌ 无法连接飞控: {e}")
        return

    # 等待与飞控建立连接
    async for conn in drone.core.connection_state():
        if conn.is_connected:
            print("✅ 飞控已连接")
            break
    await asyncio.sleep(1)

    # 健康检查：确认飞控自检通过（IMU/GPS/气压计等）
    print("🧠 等待飞控自检通过...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok:
            print("✅ 定位模块正常")
        if health.is_home_position_ok:
            print("✅ 定点设定完成")
        # if health.is_gps_ok:
        #     print("✅ GPS信号良好（室内可忽略）")
        if (
            health.is_gyrometer_calibration_ok and
            health.is_accelerometer_calibration_ok and
            health.is_local_position_ok
        ):
            print("✅ 自检通过")
            break
        # 如果全部准备好，可以解锁
        if health.is_armable:
            print("✅ 飞控自检完成，可以解锁")
            break
        print("当前状态：", health)
        await asyncio.sleep(1)

    # 定义PID增益：可在飞行中微调
    pid_x = PID(kp=1.2, ki=0.0, kd=0.4, integral_limit=1.0, output_limit=3.0)  # 北向
    pid_y = PID(kp=1.2, ki=0.0, kd=0.4, integral_limit=1.0, output_limit=3.0)  # 东向
    pid_z = PID(kp=1.0, ki=0.0, kd=0.3, integral_limit=1.0, output_limit=1.5)  # 垂直
    pid_yaw = PID(kp=0.8, ki=0.0, kd=0.2, integral_limit=0.5, output_limit=30.0)  # 偏航控制 (deg/s 或 deg)

    # 发送初始稳定的速度指令，使Offboard准备就绪
    print("📡 发送初始定点...")
    for _ in range(50):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
        await asyncio.sleep(0.05)

    # 解锁无人机
    try:
        print("🔓 解锁中...")
        await drone.action.arm()
    except Exception as e:
        print(f"❌ 解锁失败: {e}")
        return

    # 开启Offboard模式
    try:
        print("🚀 切换到Offboard模式")
        await drone.offboard.start()
    except OffboardError as e:
        print(f"❌ Offboard启动失败: {e}")
        return

    # 读取CSV轨迹点 (idx,t,px,py,pz,vx,vy,vz,ax,ay,az,yaw,mode)
    print("📄 读取轨迹文件...")
    base_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(base_dir, "simple_mission_v2.csv")
    if not os.path.isfile(csv_path):
        print(f"❌ 未找到轨迹文件: {csv_path}")
        return

    waypoints = []
    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            # 时间、X、Y、Z（下为负）、Yaw（度）、mode
            waypoints.append((float(row["t"]),
                              float(row["px"]),
                              float(row["py"]),
                              -float(row["pz"]),
                              float(row["yaw"]),
                              int(row["mode"])))
    if not waypoints:
        print("❌ 轨迹文件为空或格式错误")
        return
    total_time = waypoints[-1][0]

    # 主循环：执行轨迹跟踪
    print("🎯 开始轨迹跟踪")
    t = 0.0
    dt = 0.1  # 控制周期0.1s
    last_time = time.time()

    async for pos_vel in drone.telemetry.position_velocity_ned():
        now = time.time()
        dt_real = now - last_time
        last_time = now
        if dt_real <= 0.0:
            dt_real = dt

        # 获取当前轨迹点
        wp = get_current_waypoint(waypoints, t)
        if wp is None or t > total_time:
            break
        target_x, target_y, target_z, target_yaw, mode = wp[1], wp[2], wp[3], wp[4], wp[5]

        # 当前状态
        current = pos_vel.position
        curr_x = current.north_m
        curr_y = current.east_m
        curr_z = current.down_m
        current_yaw = pos_vel.orientation  # 使用四元数转换或heading()接口
        # 这里假设当前航向从pos_vel.orientation（四元数）计算得到偏航角
        # 略去四元数转角计算，实际可用drone.telemetry.heading()

        # 计算位置误差并做PID
        error_x = target_x - curr_x
        error_y = target_y - curr_y
        error_z = target_z - curr_z
        error_yaw = target_yaw - current_yaw  # 单位角度，可正负，注意归一化到[-180,180]
        # 简单角度归一化
        while error_yaw > 180.0: error_yaw -= 360.0
        while error_yaw < -180.0: error_yaw += 360.0

        vx = pid_x.update(error_x, dt_real)
        vy = pid_y.update(error_y, dt_real)
        vz = pid_z.update(error_z, dt_real)
        vyaw = pid_yaw.update(error_yaw, dt_real)

        # 生成速度控制指令 (NED坐标系, vyaw是期望偏航速度或角度增量)
        try:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(vx, vy, vz, current_yaw + vyaw)
            )
        except Exception as e:
            print(f"❌ 发送控制命令失败: {e}")

        # 日志输出
        print(f"[t={t:.1f}] 目标({target_x:.2f},{target_y:.2f},{target_z:.2f},{target_yaw:.1f}°) 当前位置({curr_x:.2f},{curr_y:.2f},{curr_z:.2f},{current_yaw:.1f}°) 速度命令({vx:.2f},{vy:.2f},{vz:.2f}, yaw+={vyaw:.2f})")
        
        # 时间前进
        await asyncio.sleep(dt)
        t += dt

    # 轨迹完成，降落并复位
    print("🛬 任务结束，开始降落")
    try:
        await drone.action.land()
    except Exception as e:
        print(f"❌ 降落指令失败: {e}")

    # 等待降落完成
    async for land_state in drone.telemetry.landed_state():
        if land_state == LandedState.ON_GROUND:
            print("✅ 已安全落地")
            break

    # 退出Offboard并断开
    try:
        await drone.offboard.stop()
    except Exception as e:
        print(f"⚠️ Offboard模式退出异常: {e}")
    try:
        await drone.action.disarm()
    except Exception as e:
        print(f"⚠️ 解锁失败: {e}")

    print("🏁 飞行任务完成，系统退出")

if __name__ == "__main__":
    asyncio.run(run())
