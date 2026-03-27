import asyncio
import csv
import io
import os
import math

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ================= PID 控制器 =================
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


# ================= 主程序 =================
async def run():

    drone = System()
    print("🔌 连接飞控...")

    # await drone.connect(system_address="udpin://0.0.0.0:14540")
    await drone.connect(system_address="serial:///dev/ttyUSB0:115200")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 已连接")
            break

    print("🧠 等待 EKF 就绪...")

    async for health in drone.telemetry.health():
        print("Health:", health)

        if health.is_armable:
            print("✅ 可以解锁")
            break

        await asyncio.sleep(0.5)

    # ================= PID =================
    pid_vx = PID(0.4, 0.05, 0.1, limit=0.8)
    pid_vy = PID(0.4, 0.05, 0.1, limit=0.8)
    pid_z  = PID(0.9, 0.1, 0.25, limit=0.6)

    # ================= 状态变量 =================
    current_height = 0
    vel_n = 0
    vel_e = 0

    # ================= 传感器监听 =================
    async def sensor_loop():
        nonlocal current_height, vel_n, vel_e

        async for data in drone.telemetry.position_velocity_ned():
            vel_n = data.velocity.north_m_s
            vel_e = data.velocity.east_m_s

    async def height_loop():
        nonlocal current_height
        async for dist in drone.telemetry.distance_sensor():
            current_height = dist.current_distance_m

    asyncio.create_task(sensor_loop())
    asyncio.create_task(height_loop())

    # ================= Offboard 初始化 =================
    print("🚀 初始化 Offboard")

    for _ in range(50):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    print("🔓 解锁")
    await drone.action.arm()

    try:
        await drone.offboard.start()
        print("🛫 Offboard 已启动")
    except OffboardError as e:
        print("❌ Offboard失败:", e)
        return

    dt = 0.05

    # ================= 阶段1：起飞 =================
    print("🚀 起飞阶段")

    for _ in range(40):  # 约2秒
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, -0.4, 0)
        )
        await asyncio.sleep(dt)

    # ================= 阶段2：定高悬停 =================
    print("🟡 定高悬停")

    target_height = 1.2  # 1.2米

    for _ in range(60):
        err_h = target_height - current_height
        vz = pid_z.update(err_h, dt)

        vz = max(min(vz, 0.5), -0.5)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, vz, 0)
        )
        await asyncio.sleep(dt)

    # ================= 阶段3：前进 =================
    print("🔵 前进阶段")

    forward_speed = 0.8

    for _ in range(200):

        # 高度控制
        err_h = target_height - current_height
        vz = pid_z.update(err_h, dt)

        # XY 用速度闭环（光流）
        err_vx = forward_speed - vel_n
        err_vy = 0 - vel_e

        vx = forward_speed + pid_vx.update(err_vx, dt)
        vy = pid_vy.update(err_vy, dt)

        vx = max(min(vx, 1.0), -1.0)
        vy = max(min(vy, 1.0), -1.0)
        vz = max(min(vz, 0.5), -0.5)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(vx, vy, vz, 0)
        )

        print(f"H={current_height:.2f} vx={vx:.2f} vy={vy:.2f}")

        await asyncio.sleep(dt)

    # ================= 阶段4：悬停 =================
    print("🟢 悬停")

    for _ in range(80):
        err_h = target_height - current_height
        vz = pid_z.update(err_h, dt)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, vz, 0)
        )
        await asyncio.sleep(dt)

    # ================= 阶段5：降落 =================
    print("🔴 降落")

    while current_height > 0.15:
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0.3, 0)
        )
        await asyncio.sleep(dt)

    print("🛬 落地")

    await drone.action.land()

    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            break

    await drone.action.disarm()

    try:
        await drone.offboard.stop()
    except:
        pass

    print("🎉 完成")


if __name__ == "__main__":
    asyncio.run(run())