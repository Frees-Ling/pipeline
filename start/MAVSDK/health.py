import asyncio
from mavsdk import System

async def print_health(drone):
    print("\n===== 🧠 起飞关键状态 (Health) =====")
    async for health in drone.telemetry.health():
        print(health)
        break

async def print_position(drone):
    print("\n===== 📍 本地位置 (NED) =====")
    async for pos in drone.telemetry.position_velocity_ned():
        print(f"Position: N={pos.position.north_m}, E={pos.position.east_m}, D={pos.position.down_m}")
        print(f"Velocity: N={pos.velocity.north_m_s}, E={pos.velocity.east_m_s}, D={pos.velocity.down_m_s}")
        break

async def print_gps(drone):
    print("\n===== 🌍 GPS信息 =====")
    async for gps in drone.telemetry.gps_info():
        print(gps)
        break

async def print_flight_mode(drone):
    print("\n===== ✈️ 飞行模式 =====")
    async for mode in drone.telemetry.flight_mode():
        print(mode)
        break

async def print_landed_state(drone):
    print("\n===== 🛬 起降状态 =====")
    async for state in drone.telemetry.landed_state():
        print(state)
        break

async def print_armed(drone):
    print("\n===== 🔓 是否已解锁 =====")
    async for armed in drone.telemetry.armed():
        print("Armed:", armed)
        break

async def print_battery(drone):
    print("\n===== 🔋 电池 =====")
    async for battery in drone.telemetry.battery():
        print(battery)
        break

async def print_status_text(drone):
    print("\n===== 🚨 飞控报错信息 =====")
    async for status in drone.telemetry.status_text():
        print(status)
        break

async def print_home(drone):
    print("\n===== 🏠 Home位置 =====")
    async for home in drone.telemetry.home():
        print(home)
        break

async def run():
    drone = System()
    await drone.connect(system_address="serial:///dev/cu.usbserial-110:115200")
    # roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14557"
    # await drone.connect(system_address="udpin://0.0.0.0:14540")
    
    print("等待连接...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 已连接飞控")
            break

    # ===== 核心信息（起飞必须）=====
    await print_health(drone)
    await print_position(drone)
    # await print_gps(drone)

    # ===== 飞行状态 =====
    await print_flight_mode(drone)
    await print_landed_state(drone)
    await print_armed(drone)

    # ===== 其他信息 =====
    await print_battery(drone)
    await print_home(drone)

    # ===== 飞控报错（重点！）=====
    await print_status_text(drone)

    print("\n===== ✅ 调试信息打印完成 =====")

if __name__ == "__main__":
    asyncio.run(run())