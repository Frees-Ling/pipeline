import asyncio
import time
import sys
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


<<<<<<< HEAD
async def wait_for_ekf(drone):
    print("⏳ 等待EKF稳定...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            print("✅ EKF已就绪")
            break
        await asyncio.sleep(0.5)


async def telemetry_updater(drone, state, running):
=======
class VirtualJoystick:
    """
    虚拟遥控器 - 模拟你手打杆的感觉
    没有积分，没有微分，只有简单的比例和死区
    """
    def __init__(self):
        self.deadzone = 0.05  # 5cm死区，到达目标附近就认为到了
        self.slowdown_zone = 0.1  # 30cm减速区，快到目标时慢慢推杆
        self.max_vx = 0.4  # 前进最大速度 1m/s
        self.max_vy = 0.4  # 横移最大速度 1m/s  
        self.max_vz_up = 0.5  # 上升最大速度 1m/s
        self.max_vz_down = 0.3  # 下降最大速度 0.5m/s（慢点安全）
        
    def get_stick_output(self, error):
        """
        模拟打杆：误差大->满杆，误差小->轻推，进入死区->回中
        """
        if abs(error) < self.deadzone:
            return 0.0  # 回中
        
        # 减速区：线性降低杆量
        if abs(error) < self.slowdown_zone:
            ratio = abs(error) / self.slowdown_zone  # 0~1
            return math.copysign(ratio * 0.3, error)  # 最大30%杆量
        
        # 正常区：满杆
        return math.copysign(1.0, error)


async def telemetry_updater(drone, current_state, running_flag):
    """光流传感器数据更新 - NED坐标系"""
>>>>>>> e01e62b0d38d64f370043eb112b188e5219ba3c1
    async for pos in drone.telemetry.position_velocity_ned():
        if not running[0]:
            break
<<<<<<< HEAD
        state["x"] = pos.position.north_m
        state["y"] = pos.position.east_m
        state["z"] = pos.position.down_m


async def run():
=======
        # 光流提供的位置（无GPS，基于光流+激光测距）
        current_state["x"] = pos.position.north_m  # 北向位移
        current_state["y"] = pos.position.east_m   # 东向位移
        current_state["z"] = pos.position.down_m   # 向下为正（NED惯例）


async def wait_for_altitude(drone, current_state, target_alt, direction="up", timeout=6.1):
    """
    等待到达指定高度 - 像你看高度计一样直观
    direction: "up" 或 "down"
    """
    print(f"   等待高度{'上升' if direction == 'up' else '下降'}到 {target_alt}m...")
    start = time.time()
    
    while time.time() - start < timeout:
        # 激光测距给出的相对高度（向下为正，所以需要取反）
        current_alt = -current_state["z"]
        
        if direction == "up" and current_alt >= (target_alt + current_alt) - 0.1:
            print(f"   ✅ 到达高度: {current_alt:.2f}m")
            return True
        if direction == "down" and current_alt <= (target_alt + current_alt) + 0.1:
            print(f"   ✅ 到达高度: {current_alt:.2f}m")
            return True
            
        if int(time.time() - start) % 2 == 0:
            print(f"   当前高度: {current_alt:.2f}m")
        
        await asyncio.sleep(0.1)
    
    print(f"   ⚠️ 高度等待超时")
    return False


async def move_by_velocity(drone, current_state, vx, vy, vz, duration):
    """
    直接给定速度飞一段时间 - 就像你推杆几秒然后回中
    简单粗暴，但配合光流的积分位置可以估算距离
    """
    start = time.time()
    while time.time() - start < duration:
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, 0))
        await asyncio.sleep(0.05)


async def run():
    connection_string = "serial:///dev/cu.usbserial-110:115200"
    # connection_string = 'udp://:14540'
>>>>>>> e01e62b0d38d64f370043eb112b188e5219ba3c1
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

<<<<<<< HEAD
    # ================= 起飞 =================
    print("\n📈 起飞")
=======
    # 直接给上升速度 - 就像你推油门杆
    print("推油门上升...")
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.8, 0))  # -Z是向上
    
    # 看着高度计，到了1米就停
    success = await wait_for_altitude(drone, current_state, target_alt=0.5, direction="up")
    # if not success:
    #     print("❌ 起飞失败，降落")
    #     await drone.action.land()
    #     return
>>>>>>> e01e62b0d38d64f370043eb112b188e5219ba3c1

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