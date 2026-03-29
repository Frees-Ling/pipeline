import asyncio
import math

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ================= PID =================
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

        derivative = (error - self.last_error) / dt

        self.last_error = error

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

    await drone.connect(system_address="serial:///dev/cu.usbserial-110:115200")

    # ================= 等待连接 =================
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 飞控已连接")
            break

    # ================= 等待EKF =================
    print("🧠 等待EKF稳定...")

    async for health in drone.telemetry.health():

        print("Health:", health)

        if health.is_armable:
            print("✅ 飞控允许解锁")
            break

        await asyncio.sleep(1)

    # ================= 飞控模式监控 =================
    async def monitor_mode():

        async for mode in drone.telemetry.flight_mode():
            print("MODE:", mode)

    asyncio.create_task(monitor_mode())

    # ================= 状态变量 =================
    current_height = 0
    vel_n = 0
    vel_e = 0

    # ================= 传感器监听 =================
    async def height_listener():
        nonlocal current_height

        async for dist in drone.telemetry.distance_sensor():
            current_height = dist.current_distance_m

    async def velocity_listener():
        nonlocal vel_n, vel_e

        async for data in drone.telemetry.position_velocity_ned():

            vel_n = data.velocity.north_m_s
            vel_e = data.velocity.east_m_s

    asyncio.create_task(height_listener())
    asyncio.create_task(velocity_listener())

    await asyncio.sleep(2)

    # ================= PID =================
    pid_z = PID(1.2, 0.2, 0.3, limit=0.8)

    # ================= Offboard预热 =================
    print("🔥 Offboard预热...")

    for _ in range(100):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0, 0)
        )

        await asyncio.sleep(0.02)

    # ================= ARM =================
    print("🔓 解锁")

    await drone.action.arm()

    await asyncio.sleep(1)

    # ARM后再发送控制
    for _ in range(20):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0, 0)
        )

        await asyncio.sleep(0.02)

    # ================= 启动OFFBOARD =================
    try:

        await drone.offboard.start()

        print("🟢 Offboard启动成功")

    except OffboardError as e:

        print("❌ Offboard启动失败:", e)

        return

    dt = 0.05

    # ================= 起飞阶段 =================
    print("🚀 起飞")

    for _ in range(120):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, -1.2, 0)
        )

        print("高度:", round(current_height, 2))

        await asyncio.sleep(dt)

    # ================= 定高 =================
    target_height = 1.2

    print("🟡 定高")

    for _ in range(120):

        error = target_height - current_height

        vz = pid_z.update(error, dt)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, vz, 0)
        )

        print(
            "H:",
            round(current_height, 2),
            "Vz:",
            round(vz, 2)
        )

        await asyncio.sleep(dt)

    # ================= 前进 =================
    print("🔵 前进")

    forward_speed = 0.8

    for _ in range(200):

        error = target_height - current_height

        vz = pid_z.update(error, dt)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(forward_speed, 0, vz, 0)
        )

        print(
            "H:",
            round(current_height, 2),
            "Vx:",
            forward_speed
        )

        await asyncio.sleep(dt)

    # ================= 悬停 =================
    print("🟢 悬停")

    for _ in range(100):

        error = target_height - current_height

        vz = pid_z.update(error, dt)

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, vz, 0)
        )

        await asyncio.sleep(dt)

    # ================= 降落 =================
    print("🔴 降落")

    await drone.action.land()

    async for state in drone.telemetry.landed_state():

        if state == LandedState.ON_GROUND:
            break

    print("🛬 已落地")

    await drone.action.disarm()

    try:
        await drone.offboard.stop()
    except:
        pass

    print("🎉 飞行完成")


if __name__ == "__main__":

    asyncio.run(run())