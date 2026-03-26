import asyncio
import csv
import io
import os
import anyio

from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw
from mavsdk.offboard import OffboardError
from mavsdk.telemetry import LandedState

# connection_string = '/dev/ttyUSB0' 
connection_string = 'udp://:14540'
# connection_string = "serial:///dev/cu.usbserial-110:115200"


def get_current_waypoint(waypoints, time_now):
    return next((wp for wp in waypoints if time_now <= wp[0]), None)


async def run():

    mode_descriptions = {
        0: "On the ground",
        10: "Initial climbing state",
        20: "Initial holding after climb",
        30: "Moving to start point",
        40: "Holding at start point",
        50: "Moving to maneuvering start point",
        60: "Holding at maneuver start point",
        70: "Maneuvering (trajectory)",
        80: "Holding at the end",
        90: "Returning to home",
        100: "Landing",
    }

    drone = System()
    await drone.connect(system_address=connection_string)

    print("等待飞机连接......")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("--连接成功！")
            break

    print("⏳ 等待飞控准备好...")

    async for health in drone.telemetry.health():
        print("当前状态:", health)
        if health.is_armable and health.is_local_position_ok:
            print("✅ 飞控已准备好")
            break
        await asyncio.sleep(0.5)

    print("发送初始 setpoints...")

    for i in range(100):
        await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, -1.0, 0.0))
        await asyncio.sleep(0.1)

    print("-- ARMING")
    await drone.action.arm()

    print("-- 启动 Offboard")

    try:
        await drone.offboard.start()
    except OffboardError as error:
        print(f"Offboard启动失败: {error._result.result}")
        return

    print("稳定起飞到1m...")

    for i in range(30):
        await drone.offboard.set_position_ned(
            PositionNedYaw(0.0, 0.0, -1.0, 0.0)
        )
        await asyncio.sleep(0.1)

    # CSV路径
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    print("读取轨迹:", csv_path)

    async with await anyio.open_file(csv_path, "r") as csvfile:
        content = await csvfile.read()

    waypoints = [
        (
            float(row["t"]),
            float(row["px"]),
            float(row["py"]),
            float(row["pz"]) * (-1),
            float(row["vx"]),
            float(row["vy"]),
            float(row["vz"]),
            float(row["ax"]),
            float(row["ay"]),
            float(row["az"]),
            int(row["mode"]),
        )
        for row in csv.DictReader(io.StringIO(content))
    ]

    print("开始执行轨迹")

    total_duration = waypoints[-1][0]
    t = 0
    last_mode = -1

    while t <= total_duration:

        current_waypoint = get_current_waypoint(waypoints, t)

        if current_waypoint is None:
            break

        position = current_waypoint[1:4]
        velocity = current_waypoint[4:7]
        yaw = 0

        mode_code = current_waypoint[-1]

        if last_mode != mode_code:
            print(
                f"Mode {mode_code}: {mode_descriptions.get(mode_code,'unknown')}"
            )
            last_mode = mode_code

        await drone.offboard.set_position_velocity_ned(
            PositionNedYaw(position[0], position[1], position[2], yaw),
            VelocityNedYaw(velocity[0], velocity[1], velocity[2], yaw),
        )

        timestep = 0.1
        await asyncio.sleep(timestep)
        t += timestep

    print("-- 轨迹完成")

    print("-- Landing")
    await drone.action.land()

    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            print("已降落")
            break

    print("-- 停止 Offboard")

    try:
        await drone.offboard.stop()
    except Exception as error:
        print("Offboard stop error:", error)

    print("-- Disarm")
    await drone.action.disarm()


if __name__ == "__main__":
    asyncio.run(run())