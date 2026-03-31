import asyncio
import math
import time
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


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
    async for pos in drone.telemetry.position_velocity_ned():
        if not running_flag[0]:
            break
        # 光流提供的位置（无GPS，基于光流+激光测距）
        current_state["x"] = pos.position.north_m  # 北向位移
        current_state["y"] = pos.position.east_m   # 东向位移
        current_state["z"] = pos.position.down_m   # 向下为正（NED惯例）


async def wait_for_altitude(drone, current_state, target_alt, direction="up", timeout=5.6):
    """
    等待到达指定高度 - 像你看高度计一样直观
    direction: "up" 或 "down"
    """
    print(f"   等待高度{'上升' if direction == 'up' else '下降'}到 {target_alt}m...")
    start = time.time() #1
    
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
    connection_string = "serial:///dev/cu.usbserial-130:115200"
    # connection_string = 'udp://:14540'
    drone = System()
    joystick = VirtualJoystick()

    print("🔌 连接飞控...")
    await drone.connect(system_address=connection_string)
    
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ 飞控已连接")
            break

    # 启动遥测（光流数据）
    current_state = {"x": 0.0, "y": 0.0, "z": 0.0}
    running_flag = [True]
    telemetry_task = asyncio.create_task(telemetry_updater(drone, current_state, running_flag))
    await asyncio.sleep(0.5)  # 等光流数据稳定

    # 记录起飞前的地面位置作为原点
    start_x = current_state["x"]
    start_y = current_state["y"]
    print(f"📍 地面原点: X={start_x:.2f}, Y={start_y:.2f}")

    # ========== 起飞准备 ==========
    print("\n" + "="*40)
    print("🚁 起飞准备")
    print("="*40)
    
    # 发送初始setpoint（必须，否则offboard拒绝启动）
    print("发送初始setpoint...")
    for _ in range(100):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.02)

    # 解锁
    print("解锁...")
    await drone.action.arm()
    print("✅ 已解锁")

    # ========== 阶段1: 起飞到1米 ==========
    print("\n📈 阶段1: 起飞到1米")
    
    # 先启动offboard（PX4要求offboard模式下才能用速度控制）
    try:
        await drone.offboard.start()
        print("✅ Offboard已启动")
    except OffboardError as e:
        print(f"❌ Offboard启动失败: {e}")
        return

    # 直接给上升速度 - 就像你推油门杆
    print("推油门上升...")
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.8, 0))  # -Z是向上
    
    # 看着高度计，到了1米就停
    success = await wait_for_altitude(drone, current_state, target_alt=0.5, direction="up")
    # if not success:
    #     print("❌ 起飞失败，降落")
    #     await drone.action.land()
    #     return

    # 悬停稳定1秒（像你真机操作，到位后稍微停顿）
    print("悬停稳定...")
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    # ========== 阶段2: 前进2米 ==========
    print("\n➡️ 阶段2: 前进2米")
    
    target_x = start_x + 2.0  # 从起飞点前进2米（北向）
    print(f"目标位置: X={target_x:.2f}m")
    
    # 简单循环：看位置，给速度，像手动操作
    last_print = time.time()
    while True:
        current_x = current_state["x"]
        error = target_x - current_x
        
        # 到了就停
        if abs(error) < 0.1:  # 10cm精度
            print(f"✅ 到达目标: X={current_x:.2f}m")
            break
        
        # 虚拟遥控器逻辑
        stick = joystick.get_stick_output(error)
        vx = stick * joystick.max_vx
        
        if time.time() - last_print > 1.0:
            print(f"   位置: {current_x:.2f}m, 误差: {error:.2f}m, 速度: {vx:.2f}m/s")
            last_print = time.time()
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, 0, 0, 0))
        await asyncio.sleep(0.05)

    # 悬停稳定
    print("悬停稳定...")
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    # ========== 阶段3: 降落 ==========
    print("\n🛬 阶段3: 降落")
    
    # 直接给下降速度
    print("拉油门下降...")
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0.5, 0))  # +Z是向下
    
    # 看到高度低于0.3米就进入最终着陆
    success = await wait_for_altitude(drone, current_state, target_alt=0.3, direction="down")
    
    # 最终缓慢下降
    print("最终着陆...")
    for _ in range(40):  # 2秒缓慢下降
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0.2, 0))
        await asyncio.sleep(0.05)

    # 停止offboard，切回自动降落
    try:
        await drone.offboard.stop()
        print("✅ Offboard已停止")
    except:
        pass
    
    print("执行自动降落...")
    await drone.action.land()

    # 等待落地
    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            print("✅ 已落地")
            break
        await asyncio.sleep(0.1)

    await drone.action.disarm()
    running_flag[0] = False
    
    print("\n🎉 任务完成！")
    print(f"   起飞点: ({start_x:.2f}, {start_y:.2f})")
    print(f"   结束点: ({current_state['x']:.2f}, {current_state['y']:.2f})")


if __name__ == "__main__":
    asyncio.run(run())