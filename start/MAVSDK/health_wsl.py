import asyncio
from mavsdk import System


# ===== 通用：打印一次数据 =====
async def print_once(title, generator):
    print(f"\n===== {title} =====")
    try:
        async for data in generator:
            print(data)
            break
    except Exception as e:
        print(f"读取失败: {e}")


async def run():
    drone = System()

    print("🚀 正在连接飞控...")

    # ✅ 必须先 connect
    await drone.connect(system_address="udp://:14540")

    # ===== 等待连接 =====
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 已连接飞控")
            break

    # ===== 等待定位（更稳）=====
    print("⏳ 等待本地位置估计...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            print("✅ 本地位置 OK（可以飞）")
            break

    # =========================
    # 🧠 核心状态（飞行必须）
    # =========================
    await print_once("🧠 Health", drone.telemetry.health())
    await print_once("📍 本地位置 (NED)", drone.telemetry.position_velocity_ned())
    await print_once("🌍 GPS信息", drone.telemetry.gps_info())

    # =========================
    # ✈️ 飞行状态
    # =========================
    await print_once("✈️ 飞行模式", drone.telemetry.flight_mode())
    await print_once("🛬 起降状态", drone.telemetry.landed_state())
    await print_once("🔓 是否已解锁", drone.telemetry.armed())
    await drone.action.arm()

    # =========================
    # 🔋 系统信息
    # =========================
    await print_once("🔋 电池", drone.telemetry.battery())
    await print_once("🏠 Home位置", drone.telemetry.home())

    # =========================
    # 🚨 飞控报错（重要）
    # =========================
    print("\n===== 🚨 飞控报错信息（监听3秒）=====")
    try:
        async for status in drone.telemetry.status_text():
            print(status)
            await asyncio.sleep(3)
            break
    except Exception as e:
        print(f"读取失败: {e}")

    print("\n===== ✅ 调试信息打印完成 =====")


if __name__ == "__main__":
    asyncio.run(run())