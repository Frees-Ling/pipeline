#!/usr/bin/env python3
"""PX4 takeoff control using MAVSDK - 修复版"""

import asyncio
import math
import time
from datetime import datetime
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


class ColorFormatter:
    """终端颜色格式化器"""
    HEADER = '\033[95m'
    BLUE = '\033[94m'
    CYAN = '\033[96m'
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BOLD = '\033[1m'
    UNDERLINE = '\033[4m'
    END = '\033[0m'
    
    @classmethod
    def info(cls, text):
        return f"{cls.BLUE}ℹ {text}{cls.END}"
    
    @classmethod
    def success(cls, text):
        return f"{cls.GREEN}✓ {text}{cls.END}"
    
    @classmethod
    def warning(cls, text):
        return f"{cls.YELLOW}⚠ {text}{cls.END}"
    
    @classmethod
    def error(cls, text):
        return f"{cls.RED}✗ {text}{cls.END}"
    
    @classmethod
    def header(cls, text):
        return f"{cls.BOLD}{cls.CYAN}▶ {text}{cls.END}"
    
    @classmethod
    def status_box(cls, title, content_lines):
        width = 60
        lines = [f"{cls.CYAN}┌{'─' * (width-2)}┐{cls.END}"]
        lines.append(f"{cls.CYAN}│{cls.BOLD}{title:^{width-2}}{cls.END}{cls.CYAN}│{cls.END}")
        lines.append(f"{cls.CYAN}├{'─' * (width-2)}┤{cls.END}")
        for line in content_lines:
            lines.append(f"{cls.CYAN}│{cls.END} {line:<{width-3}}{cls.CYAN}│{cls.END}")
        lines.append(f"{cls.CYAN}└{'─' * (width-2)}┘{cls.END}")
        return "\n".join(lines)


class VirtualJoystick:
    def __init__(self):
        self.deadzone = 0.05
        self.slowdown_zone = 0.1
        self.max_vx = 0.4

    def get_stick_output(self, error):
        if abs(error) < self.deadzone:
            return 0.0
        if abs(error) < self.slowdown_zone:
            ratio = abs(error) / self.slowdown_zone
            return math.copysign(ratio * 0.3, error)
        return math.copysign(1.0, error)


class DroneMonitor:
    """无人机状态监测器"""
    def __init__(self):
        self.stats = {
            'start_time': time.time(),
            'max_altitude': 0.0,
            'max_speed': 0.0,
            'total_distance': 0.0,
            'last_position': None,
            'velocity_samples': [],
            'battery_samples': []
        }
    
    def update(self, position, velocity, battery):
        current_alt = -position['z']
        if current_alt > self.stats['max_altitude']:
            self.stats['max_altitude'] = current_alt
        
        speed = math.sqrt(velocity['vx']**2 + velocity['vy']**2 + velocity['vz']**2)
        if speed > self.stats['max_speed']:
            self.stats['max_speed'] = speed
        
        self.stats['velocity_samples'].append(speed)
        if len(self.stats['velocity_samples']) > 100:
            self.stats['velocity_samples'].pop(0)
        
        if battery:
            self.stats['battery_samples'].append(battery.get('remaining', 0))
            if len(self.stats['battery_samples']) > 50:
                self.stats['battery_samples'].pop(0)
        
        if self.stats['last_position']:
            dx = position['x'] - self.stats['last_position']['x']
            dy = position['y'] - self.stats['last_position']['y']
            dz = position['z'] - self.stats['last_position']['z']
            self.stats['total_distance'] += math.sqrt(dx**2 + dy**2 + dz**2)
        
        self.stats['last_position'] = position.copy()
    
    def get_flight_time(self):
        return time.time() - self.stats['start_time']
    
    def get_avg_speed(self):
        if not self.stats['velocity_samples']:
            return 0.0
        return sum(self.stats['velocity_samples']) / len(self.stats['velocity_samples'])


async def telemetry_updater(drone, current_state, current_velocity, battery_state, health_state, flight_mode, gps_info, running_flag, monitor):
    """增强版遥测数据更新器"""
    
    async def position_task():
        async for pos in drone.telemetry.position_velocity_ned():
            if not running_flag[0]:
                break
            current_state['x'] = pos.position.north_m
            current_state['y'] = pos.position.east_m
            current_state['z'] = pos.position.down_m
            current_state['timestamp'] = time.time()
    
    async def velocity_task():
        async for vel in drone.telemetry.velocity_ned():
            if not running_flag[0]:
                break
            current_velocity['vx'] = vel.north_m_s
            current_velocity['vy'] = vel.east_m_s
            current_velocity['vz'] = vel.down_m_s
    
    async def battery_task():
        async for bat in drone.telemetry.battery():
            if not running_flag[0]:
                break
            battery_state['remaining'] = bat.remaining_percent
            battery_state['voltage'] = bat.voltage_v
            battery_state['current'] = bat.current_battery_a
    
    async def health_task():
        async for health in drone.telemetry.health():
            if not running_flag[0]:
                break
            health_state['is_armable'] = health.is_armable
            health_state['gyro_calibration_ok'] = health.gyro_calibration_ok
            health_state['accel_calibration_ok'] = health.accelerometer_calibration_ok
            health_state['mag_calibration_ok'] = health.magnetometer_calibration_ok
            health_state['local_position_ok'] = health.local_position_ok
    
    async def flight_mode_task():
        async for mode in drone.telemetry.flight_mode():
            if not running_flag[0]:
                break
            flight_mode['mode'] = str(mode)
    
    async def gps_task():
        async for gps in drone.telemetry.gps_info():
            if not running_flag[0]:
                break
            gps_info['num_satellites'] = gps.num_satellites
            gps_info['fix_type'] = str(gps.fix_type)
    
    tasks = [
        asyncio.create_task(position_task()),
        asyncio.create_task(velocity_task()),
        asyncio.create_task(battery_task()),
        asyncio.create_task(health_task()),
        asyncio.create_task(flight_mode_task()),
        asyncio.create_task(gps_task())
    ]
    
    async def monitor_updater():
        while running_flag[0]:
            monitor.update(current_state, current_velocity, battery_state)
            await asyncio.sleep(0.1)
    
    tasks.append(asyncio.create_task(monitor_updater()))
    await asyncio.gather(*tasks)


def print_status_header(title):
    """打印状态栏标题"""
    print(f"\n{ColorFormatter.CYAN}{'='*70}{ColorFormatter.END}")
    print(f"{ColorFormatter.BOLD}{ColorFormatter.CYAN}  {title}{ColorFormatter.END}")
    print(f"{ColorFormatter.CYAN}{'='*70}{ColorFormatter.END}")


def print_position_status(state, velocity, mode):
    """打印位置状态"""
    alt = -state['z']
    lines = [
        f"{ColorFormatter.CYAN}位置:{ColorFormatter.END} X:{state['x']:7.2f}m Y:{state['y']:7.2f}m Z:{alt:6.2f}m",
        f"{ColorFormatter.CYAN}速度:{ColorFormatter.END} Vx:{velocity['vx']:6.2f} Vy:{velocity['vy']:6.2f} Vz:{velocity['vz']:6.2f} m/s",
        f"{ColorFormatter.CYAN}模式:{ColorFormatter.END} {mode.get('mode', 'Unknown')}"
    ]
    print(ColorFormatter.status_box("飞行状态", lines))


def print_battery_status(battery):
    """打印电池状态"""
    remaining = battery.get('remaining', 0)
    voltage = battery.get('voltage', 0)
    current = battery.get('current', 0)
    
    if remaining > 50:
        color = ColorFormatter.GREEN
        status = "良好"
    elif remaining > 20:
        color = ColorFormatter.YELLOW
        status = "注意"
    else:
        color = ColorFormatter.RED
        status = "警告"
    
    lines = [
        f"{color}电量:{ColorFormatter.END} {remaining:.1f}% [{status}]",
        f"{ColorFormatter.CYAN}电压:{ColorFormatter.END} {voltage:.2f}V",
        f"{ColorFormatter.CYAN}电流:{ColorFormatter.END} {current:.2f}A"
    ]
    print(ColorFormatter.status_box("电池状态", lines))


def print_health_status(health):
    """打印健康检查状态"""
    checks = [
        ("陀螺仪校准", health.get('gyro_calibration_ok', False)),
        ("加速度计校准", health.get('accel_calibration_ok', False)),
        ("磁力计校准", health.get('mag_calibration_ok', False)),
        ("本地定位", health.get('local_position_ok', False)),
        ("可解锁", health.get('is_armable', False))
    ]
    
    lines = []
    for name, ok in checks:
        symbol = ColorFormatter.success("✓") if ok else ColorFormatter.error("✗")
        status = "正常" if ok else "异常"
        lines.append(f"{symbol} {name}: {status}")
    
    print(ColorFormatter.status_box("系统健康检查", lines))


async def wait_for_altitude_controlled(drone, current_state, current_velocity, target_alt, direction='up', timeout=15, monitor=None):
    """
    带主动控制的高度等待 - 关键修复：
    1. PD控制防止过冲
    2. 到达后主动制动
    3. 速度接近0才确认完成
    """
    print_status_header(f"高度控制: 目标 {target_alt}m [{direction}]")
    
    # PD控制参数
    kp = 0.8  # 比例增益
    kd = 0.5  # 微分增益（阻尼，防止过冲的关键）
    max_vz = 0.8  # 最大垂直速度
    
    start = time.time()
    last_print = 0
    reached_time = None
    brake_phase = False
    
    while time.time() - start < timeout:
        current_alt = -current_state['z']
        current_vz = -current_velocity['vz']  # 转换为UP为正
        
        error = target_alt - current_alt
        
        # 判断是否到达（高度接近且速度很小）
        height_ok = abs(error) < 0.1
        velocity_ok = abs(current_vz) < 0.15
        
        if height_ok and velocity_ok and not brake_phase:
            reached_time = time.time()
            brake_phase = True
            print(f"\n{ColorFormatter.success('目标高度已达成! 执行制动锁定...')}")
        
        # 制动阶段：主动抑制速度
        if brake_phase:
            # 发反向速度抵消惯性，然后保持
            brake_gain = 0.3
            vx = -current_velocity['vx'] * brake_gain
            vy = -current_velocity['vy'] * brake_gain
            vz = -current_velocity['vz'] * brake_gain  # 抵消垂直速度
            
            await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, 0))
            
            # 检查是否稳定
            speed = math.sqrt(current_velocity['vx']**2 + current_velocity['vy']**2 + current_velocity['vz']**2)
            if speed < 0.1:
                print(f"{ColorFormatter.success('无人机已稳定锁定')}")
                return True
            
            if time.time() - reached_time > 3.0:
                print(f"{ColorFormatter.warning('制动超时，但已接近目标')}")
                return True
            
            await asyncio.sleep(0.05)
            continue
        
        # 正常PD控制阶段
        # P项：根据误差计算目标速度
        target_vz_speed = kp * error
        
        # D项：速度阻尼（防止过冲的关键）
        if direction == 'up' and error < 0.5:  # 接近目标时加强阻尼
            damping = kd * max(0, current_vz)
            target_vz_speed -= damping
        elif direction == 'down' and error > -0.5:
            damping = kd * abs(min(0, current_vz))
            target_vz_speed += damping
        
        # 限制速度
        target_vz_speed = max(-max_vz, min(max_vz, target_vz_speed))
        
        # 转换为NED坐标（UP为负）
        vz_cmd = -target_vz_speed
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, vz_cmd, 0))
        
        # 状态输出
        if time.time() - last_print > 0.5:
            bar_width = 30
            if direction == 'up':
                progress = min(current_alt / target_alt, 1.0) if target_alt > 0 else 1.0
            else:
                progress = 1.0
            
            filled = int(bar_width * progress)
            bar = f"{'█' * filled}{'░' * (bar_width - filled)}"
            
            print(f"\r  {ColorFormatter.CYAN}高度:{ColorFormatter.END} {current_alt:5.2f}m "
                  f"{ColorFormatter.CYAN}误差:{ColorFormatter.END} {error:5.2f}m "
                  f"{ColorFormatter.CYAN}速度:{ColorFormatter.END} {current_vz:5.2f}m/s "
                  f"[{bar}] {progress*100:5.1f}%", end='', flush=True)
            last_print = time.time()
        
        await asyncio.sleep(0.05)
    
    print(f"\n{ColorFormatter.warning('高度控制超时')}")
    return False


async def hover_precise(drone, current_state, current_velocity, duration, description="精确悬停"):
    """
    精确悬停控制 - 主动位置保持
    不是简单的发0速度，而是根据位置误差主动修正
    """
    print_status_header(f"任务阶段: {description}")
    print(f"  {ColorFormatter.info('启动位置保持控制（主动抑制漂移）...')}")
    
    # 记录悬停目标位置
    target_x = current_state['x']
    target_y = current_state['y']
    target_z = current_state['z']
    
    # 悬停PD参数
    kp = 0.3  # 位置比例
    kd = 0.2  # 速度阻尼
    
    start = time.time()
    last_print = 0
    
    while time.time() - start < duration:
        elapsed = time.time() - start
        remaining = duration - elapsed
        
        # 计算位置误差
        err_x = target_x - current_state['x']
        err_y = target_y - current_state['y']
        err_z = target_z - current_state['z']
        
        # PD控制：速度 = P*误差 - D*当前速度
        vx = kp * err_x - kd * current_velocity['vx']
        vy = kp * err_y - kd * current_velocity['vy']
        vz = kp * err_z - kd * current_velocity['vz']
        
        # 限制速度
        max_v = 0.3
        vx = max(-max_v, min(max_v, vx))
        vy = max(-max_v, min(max_v, vy))
        vz = max(-max_v, min(max_v, vz))
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, 0))
        
        # 状态输出
        if time.time() - last_print > 1.0:
            alt = -current_state['z']
            drift_xy = math.sqrt(err_x**2 + err_y**2)
            drift_z = abs(err_z)
            print(f"  {ColorFormatter.CYAN}高度:{ColorFormatter.END} {alt:5.2f}m "
                  f"{ColorFormatter.CYAN}水平漂移:{ColorFormatter.END} {drift_xy:5.2f}m "
                  f"{ColorFormatter.CYAN}垂直漂移:{ColorFormatter.END} {drift_z:5.2f}m "
                  f"{ColorFormatter.CYAN}剩余:{ColorFormatter.END} {remaining:5.1f}s")
            last_print = time.time()
        
        await asyncio.sleep(0.05)
    
    print(f"  {ColorFormatter.success('悬停完成')}")


async def move_by_velocity(drone, vx, vy, vz, duration, current_state, current_velocity, description=""):
    """带状态输出的速度控制移动"""
    print_status_header(f"速度控制: {description}")
    print(f"  目标速度: Vx={vx:.2f}, Vy={vy:.2f}, Vz={vz:.2f} m/s")
    print(f"  持续时间: {duration}s")
    
    start = time.time()
    last_print = 0
    
    while time.time() - start < duration:
        elapsed = time.time() - start
        remaining = duration - elapsed
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, 0))
        
        if time.time() - last_print > 0.5:
            speed = math.sqrt(current_velocity['vx']**2 + current_velocity['vy']**2 + current_velocity['vz']**2)
            print(f"\r  {ColorFormatter.CYAN}实际速度:{ColorFormatter.END} {speed:.2f}m/s "
                  f"{ColorFormatter.CYAN}剩余时间:{ColorFormatter.END} {remaining:.1f}s", end='', flush=True)
            last_print = time.time()
        
        await asyncio.sleep(0.05)
    
    print(f"\n{ColorFormatter.success('速度控制完成')}")


async def pre_flight_check(drone, health_state, battery_state, gps_info):
    """飞行前检查"""
    print_status_header("飞行前检查")
    
    print("  等待传感器数据...")
    await asyncio.sleep(2)
    
    print_health_status(health_state)
    await asyncio.sleep(0.5)
    print_battery_status(battery_state)
    
    checks = [
        ("电池电量", battery_state.get('remaining', 0) > 20),
        ("传感器校准", all([
            health_state.get('gyro_calibration_ok', False),
            health_state.get('accel_calibration_ok', False),
            health_state.get('mag_calibration_ok', False)
        ])),
        ("定位系统", health_state.get('local_position_ok', False)),
        ("可解锁", health_state.get('is_armable', False))
    ]
    
    all_passed = True
    print(f"\n{ColorFormatter.CYAN}检查清单:{ColorFormatter.END}")
    for name, passed in checks:
        if passed:
            print(f"  {ColorFormatter.success(name + ': 通过')}")
        else:
            print(f"  {ColorFormatter.error(name + ': 未通过')}")
            all_passed = False
    
    if all_passed:
        print(f"\n{ColorFormatter.success('✓ 飞行前检查全部通过，可以起飞')}")
    else:
        print(f"\n{ColorFormatter.warning('⚠ 部分检查未通过，请检查无人机状态')}")
    
    return all_passed


async def run():
    connection_string = 'serial:///dev/cu.usbserial-110:115200'
    drone = System()
    joystick = VirtualJoystick()
    monitor = DroneMonitor()
    
    print_status_header("PX4 无人机控制系统启动 [修复版]")
    print(f"{ColorFormatter.CYAN}连接字符串:{ColorFormatter.END} {connection_string}")
    print(f"{ColorFormatter.CYAN}启动时间:{ColorFormatter.END} {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"{ColorFormatter.YELLOW}修复内容:{ColorFormatter.END} 1)PD控制防过冲 2)主动制动 3)精确悬停保持")
    
    # 连接飞控
    print(f"\n{ColorFormatter.header('正在连接飞控...')}")
    await drone.connect(system_address=connection_string)
    
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(f"{ColorFormatter.success('飞控已连接')}")
            break
    
    # 初始化状态变量
    current_state = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'timestamp': 0}
    current_velocity = {'vx': 0.0, 'vy': 0.0, 'vz': 0.0}
    battery_state = {'remaining': 0.0, 'voltage': 0.0, 'current': 0.0}
    health_state = {}
    flight_mode = {'mode': 'Unknown'}
    gps_info = {'num_satellites': 0, 'fix_type': 'Unknown'}
    running_flag = [True]
    
    # 启动遥测任务
    print(f"{ColorFormatter.info('启动遥测数据流...')}")
    telemetry_task = asyncio.create_task(
        telemetry_updater(drone, current_state, current_velocity, battery_state, 
                         health_state, flight_mode, gps_info, running_flag, monitor)
    )
    await asyncio.sleep(1)
    
    # 飞行前检查
    await pre_flight_check(drone, health_state, battery_state, gps_info)
    
    # 解锁
    print_status_header("解锁无人机")
    print(f"  {ColorFormatter.info('发送解锁指令...')}")
    await drone.action.arm()
    await asyncio.sleep(1)
    print(f"  {ColorFormatter.success('无人机已解锁')}")
    
    # 启动Offboard模式
    print_status_header("启动Offboard模式")
    print(f"  {ColorFormatter.info('发送初始速度指令序列...')}")
    for i in range(50):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        if i % 10 == 0:
            print(f"    初始化进度: {(i+1)/50*100:.0f}%")
        await asyncio.sleep(0.02)
    
    await drone.offboard.start()
    print(f"  {ColorFormatter.success('Offboard模式已激活')}")
    
    # 打印初始状态
    print_position_status(current_state, current_velocity, flight_mode)
    print_battery_status(battery_state)
    
    # ========== 起飞序列 ==========
    print_status_header("任务阶段: 起飞")
    
    # 阶段1: 快速上升到接近目标
    print(f"  {ColorFormatter.info('阶段1: 快速上升...')}")
    await move_by_velocity(drone, 0, 0, -0.6, 2, current_state, current_velocity, "加速上升")
    
    # 阶段2: PD控制精确到目标高度（关键修复）
    print(f"  {ColorFormatter.info('阶段2: PD控制精确高度...')}")
    await wait_for_altitude_controlled(drone, current_state, current_velocity, 1.0, 'up', 20, monitor)
    
    # 阶段3: 精确悬停稳定
    await hover_precise(drone, current_state, current_velocity, 3.0, "起飞后稳定")
    
    # ========== 前进任务 ==========
    print_status_header("任务阶段: 前进")
    target_x = current_state['x'] + 2.0
    print(f"  目标位置: X={target_x:.2f}m (当前: {current_state['x']:.2f}m)")
    
    last_print = time.time()
    control_start = time.time()
    
    while True:
        current_x = current_state['x']
        error = target_x - current_x
        
        if abs(error) < 0.1:
            print(f"\n  {ColorFormatter.success('前进目标已达成!')}")
            break
        
        vx = joystick.get_stick_output(error) * joystick.max_vx
        
        if time.time() - last_print > 0.5:
            progress = (2.0 - error) / 2.0 * 100
            speed = math.sqrt(current_velocity['vx']**2 + current_velocity['vy']**2)
            print(f"\r  {ColorFormatter.CYAN}位置:{ColorFormatter.END} {current_x:.2f}m "
                  f"{ColorFormatter.CYAN}误差:{ColorFormatter.END} {error:.2f}m "
                  f"{ColorFormatter.CYAN}速度:{ColorFormatter.END} {vx:.2f}m/s "
                  f"{ColorFormatter.CYAN}进度:{ColorFormatter.END} {progress:.1f}%", end='', flush=True)
            last_print = time.time()
        
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, 0, 0, 0))
        await asyncio.sleep(0.05)
        
        if time.time() - control_start > 30:
            print(f"\n  {ColorFormatter.warning('前进控制超时')}")
            break
    
    # 精确悬停
    await hover_precise(drone, current_state, current_velocity, 2.0, "前进后稳定")
    
    # ========== 降落序列 ==========
    print_status_header("任务阶段: 降落")
    
    # 阶段1: 缓慢下降
    print(f"  {ColorFormatter.info('阶段1: 缓慢下降...')}")
    await move_by_velocity(drone, 0, 0, 0.3, 3, current_state, current_velocity, "下降中")
    
    # 阶段2: PD控制精确到接近地面
    print(f"  {ColorFormatter.info('阶段2: PD控制接近地面...')}")
    await wait_for_altitude_controlled(drone, current_state, current_velocity, 0.3, 'down', 15, monitor)
    
    # 阶段3: 最终着陆
    print(f"  {ColorFormatter.info('阶段3: 最终着陆...')}")
    await move_by_velocity(drone, 0, 0, 0.2, 2, current_state, current_velocity, "着陆")
    
    # ========== 任务结束 ==========
    print_status_header("任务结束")
    print(f"  {ColorFormatter.info('停止Offboard模式...')}")
    try:
        await drone.offboard.stop()
        print(f"  {ColorFormatter.success('Offboard模式已停止')}")
    except OffboardError as e:
        print(f"  {ColorFormatter.warning(f'停止Offboard时出错: {e}')}")
    
    print(f"  {ColorFormatter.info('发送降落指令...')}")
    await drone.action.land()
    
    print(f"  {ColorFormatter.info('等待降落完成...')}")
    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            print(f"  {ColorFormatter.success('无人机已着陆')}")
            break
        await asyncio.sleep(0.1)
    
    print(f"  {ColorFormatter.info('锁定无人机...')}")
    await drone.action.disarm()
    print(f"  {ColorFormatter.success('无人机已锁定')}")
    
    # 停止遥测
    running_flag[0] = False
    await telemetry_task
    
    # 打印最终统计
    print_status_header("飞行报告")
    lines = [
        f"{ColorFormatter.CYAN}飞行时间:{ColorFormatter.END} {monitor.get_flight_time():.1f}s",
        f"{ColorFormatter.CYAN}最大高度:{ColorFormatter.END} {monitor.stats['max_altitude']:.2f}m",
        f"{ColorFormatter.CYAN}最大速度:{ColorFormatter.END} {monitor.stats['max_speed']:.2f}m/s",
        f"{ColorFormatter.CYAN}平均速度:{ColorFormatter.END} {monitor.get_avg_speed():.2f}m/s",
        f"{ColorFormatter.CYAN}飞行距离:{ColorFormatter.END} {monitor.stats['total_distance']:.2f}m"
    ]
    print(ColorFormatter.status_box("飞行统计", lines))
    print_position_status(current_state, current_velocity, flight_mode)
    print_battery_status(battery_state)
    
    print(f"\n{ColorFormatter.GREEN}{'='*70}{ColorFormatter.END}")
    print(f"{ColorFormatter.GREEN}{ColorFormatter.BOLD}  任务圆满完成!{ColorFormatter.END}")
    print(f"{ColorFormatter.GREEN}{'='*70}{ColorFormatter.END}\n")


if __name__ == '__main__':
    asyncio.run(run())