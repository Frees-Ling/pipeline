import asyncio
import time
import sys
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


async def wait_for_ekf(drone):
    print("⏳ 等待EKF稳定...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            print("✅ EKF已就绪")
            break
        await asyncio.sleep(0.5)


async def telemetry_updater(drone, state, running):
    async for pos in drone.telemetry.position_velocity_ned():
        if not running[0]:
            break
        state["x"] = pos.position.north_m
        state["y"] = pos.position.east_m
        state["z"] = pos.position.down_m


async def run():
    drone = System()

    print("🔌 连接飞控...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    async for s in drone.core.connection_state():
        if s.is_connected:
            print("✅ 已连接")
            break

    await wait_for_ekf(drone)

    state = {"x": 0, "y": 0, "z": 0}
    running = [True]
    asyncio.create_task(telemetry_updater(drone, state, running))

    await asyncio.sleep(2)

    print(f"📍 原点: {state}")

    ctrl = {"vx": 0.0, "vy": 0.0, "vz": 0.0}

    async def send_loop():
        while True:
            await drone.offboard.set_velocity_ned(
                VelocityNedYaw(ctrl["vx"], ctrl["vy"], ctrl["vz"], 0)
            )
            await asyncio.sleep(0.05)

    asyncio.create_task(send_loop())
    await asyncio.sleep(2)

    # ================= 解锁 =================
    print("🔓 解锁...")
    armed = False
    for i in range(5):
        try:
            await drone.action.arm()
            print("✅ 已解锁")
            armed = True
            break
        except Exception as e:
            print(f"❌ 解锁失败 {i+1}: {e}")
            await asyncio.sleep(1)

    if not armed:
        print("❌ 未解锁，退出")
        return

    # ================= Offboard =================
    print("🚀 启动Offboard...")
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print(f"❌ Offboard失败: {e}")
        return

    # ================= 起飞 =================
    print("\n📈 起飞")

    takeoff_start = time.time()
    took_off = False

    while True:
        alt = -state["z"]

        if alt > 0.2:
            took_off = True

        if alt > 1.0:
            print(f"✅ 到达高度 {alt:.2f}m")
            break

        if time.time() - takeoff_start > 10:
            print("❌ 起飞失败（高度没变化）")
            return

        ctrl["vz"] = -0.6
        await asyncio.sleep(0.05)

    ctrl["vz"] = 0
    await asyncio.sleep(2)

    # ================= 前进 =================
    print("\n➡️ 前进")

    start_x = state["x"]
    move_start = time.time()
    moved = False

    while True:
        dx = state["x"] - start_x

        if abs(dx) > 0.2:
            moved = True

        if dx > 2.0:
            print(f"✅ 前进完成 {dx:.2f}m")
            break

        if time.time() - move_start > 15:
            print("❌ 前进失败（位置没变化）")
            return

        ctrl["vx"] = 0.6
        await asyncio.sleep(0.05)

    ctrl["vx"] = 0
    await asyncio.sleep(2)

    # ================= 降落 =================
    print("\n🛬 降落")

    while True:
        alt = -state["z"]

        if alt < 0.2:
            print("✅ 接近地面")
            break

        ctrl["vz"] = 0.3
        await asyncio.sleep(0.05)

    ctrl["vz"] = 0

    print("执行 land()")
    await drone.action.land()

    async for l in drone.telemetry.landed_state():
        if l == LandedState.ON_GROUND:
            print("✅ 已落地")
            break

    await drone.action.disarm()
    running[0] = False

    print("\n🎉 完成！")


if __name__ == "__main__":
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        print("中断退出")
        sys.exit(0)