import asyncio
import csv
import io
import anyio
from pymavlink import mavutil
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw
from mavsdk.offboard import OffboardError
from mavsdk.telemetry import LandedState

# connection_string = '/dev/ttyUSB0'
connection_string = 'udp://:14540'
baud_rate = 115200

def get_current_waypoint(waypoint, time):
    return next((wp for wp in waypoint if time <= wp[0]), None)

async def run():
    # mode define
    
    mode_descriptions = {
        0: "On the ground",
        10: "Initial climbing state",
        20: "Initial holding after climb",
        30: "Moving to start point",
        40: "Holding at start point",
        50: "Moving to maneuvering start point",
        60: "Holding at maneuver start point",
        70: "Maneuvering (trajectory)",
        80: "Holding at the end of the trajectory coordinate",
        90: "Returning to home coordinate",
        100: "Landing",
    }

    # connect
    drone = System()
    # await drone.connect(system_address="serial:///dev/ttyUSB0:115200")
    # roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"
    await drone.connect(system_address="udp://0.0.0.0:14540")

    # wait for drone connect
    print("等待飞机连接......")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("--连接成功！")
            break

    # wait for global map
    # print("等待世界坐标......")
    # async for health in drone.telemetry.health():
    #     if health.is_global_position_ok and health.is_home_position_ok:
    #         print("-- 世界初始坐标定位成功")
    #         break

    # print("等待本地位置估计......")
    # async for health in drone.telemetry.health():
    #     if health.is_local_position_ok:
    #         print("-- 本地位置OK（可飞）")
    #         break
    
    print("⏳ 等待飞控完全准备好（可解锁）...")

    async for health in drone.telemetry.health():
        print("当前状态:", health)

        if health.is_armable:
            print("✅ 飞控已准备好，可以解锁")
            break

    # print("跳过位置检查（测试模式）")
    # await asyncio.sleep(2)

    # unlock arm
    print("-- ARMING")
    await drone.action.arm()

    print("set initial setpoint")
    startSetpoint = PositionNedYaw(0.0, 0.0, 0.0, 0.0)
    await drone.offboard.set_position_ned(startSetpoint)

    # start offboard mode
    print("--starting offboard")
    try:
        await drone.offboard.start()
    except OffboardError as error:
        print(f"开始外部控制模式，失败代码{error._result.result}")
        print("解锁失败")
        await drone.action.disarm()
        return

    # read data from csv
    async with await anyio.open_file(
        "simple_mission_v2.csv", "r", newline=""
    ) as csvfile:
        content = await csvfile.read()
    waypoints = [
        (
            float(row["t"]),
            float(row["px"]),
            float(row["py"]),
            float(row["pz"]),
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

    print("执行轨迹")
    total_duration = waypoints[-1][0]
    t = 0
    last_mode = 0
    while t <= total_duration:
        current_waypoint = get_current_waypoint(waypoints, t)
        if current_waypoint is None:
            # END
            break

        position = current_waypoint[1:4]
        velocity = current_waypoint[4:7]
        _acceleration = current_waypoint[7:10]
        mode_code = current_waypoint[-1]
        if last_mode != mode_code:
            print(
                "Mode Number: "
                + f"{mode_code}, Description: {mode_descriptions[mode_code]}"
            )
            last_mode = mode_code

        await drone.offboard.set_position_velocity_ned(
            PositionNedYaw(*position, current_waypoint[10]),
            VelocityNedYaw(*velocity, current_waypoint[10]),
        )

        timeStep = 0.1
        await asyncio.sleep(timeStep)
        t += timeStep

    print("-- shape completed")

    print("-- Landing")
    await drone.action.land()

    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            break

    print("-- stop offboard")
    try:
        await drone.offboard.stop()
    except Exception as error:
        print(f"错误外部控制。错误代码{error}")

    print("-- DisArming")
    await drone.action.disarm()


if __name__ == "__main__":
    asyncio.run(run())
