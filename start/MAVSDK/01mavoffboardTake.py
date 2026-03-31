#!/usr/bin/env python3
"""
PX4 起飞控制程序 - 优化版 v6
增加 OFFBOARD 模式支持，修复高度获取问题

使用方法:
    python mavlink_takeoff.py -p COM8 -b 115200 -a 1.3
"""

from pymavlink import mavutil
import time
import sys
import math
import argparse
import threading

# 默认 起飞高度 1 米，前进距离 2 米（NED 北向）
DEFAULT_TAKEOFF_ALTITUDE = 1.0
TARGET_FORWARD_DISTANCE = 2.0


class MAVLinkTakeoffController:
    def __init__(self, connection_string, baud=57600):
        """
        初始化 MAVLink 连接
        """
        print(f"正在连接飞控: {connection_string}")
        
        if connection_string.startswith('udp:'):
            self.master = mavutil.mavlink_connection(connection_string)
        else:
            self.master = mavutil.mavlink_connection(connection_string, baud=baud)
        
        print("等待心跳包...")
        self.master.wait_heartbeat()
        print(f"连接成功！系统: {self.master.target_system}, 组件: {self.master.target_component}")
        
        # 当前位置缓存（NED）
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_altitude = 0.0
        self.altitude_lock = threading.Lock()
        
        # 启动高度/位置监听线程
        self.running = True
        self.altitude_thread = threading.Thread(target=self._monitor_altitude, daemon=True)
        self.altitude_thread.start()
        
        # 请求数据流
        self._request_data_streams()
        
        # 等待飞控稳定
        time.sleep(2)
    
    def _request_data_streams(self):
        """请求数据流，确保能收到位置信息"""
        # 请求 GLOBAL_POSITION_INT 数据流
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            1,  # 启用
            10  # 10Hz
        )
        
        # 请求 EXTENDED_STATUS 数据流（包含解锁状态）
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            1,  # 启用
            10  # 10Hz
        )
    
    def _monitor_altitude(self):
        """后台线程持续获取高度"""
        while self.running:
            try:
                # 尝试多种消息类型获取高度
                msg = self.master.recv_match(type='GLOBAL_POSITION_INT', 
                                             blocking=True, timeout=0.5)
                if msg:
                    with self.altitude_lock:
                        self.current_altitude = msg.relative_alt / 1000.0
                    continue
                
                # 备用：从 LOCAL_POSITION_NED 获取位置与高度
                msg = self.master.recv_match(type='LOCAL_POSITION_NED', 
                                             blocking=True, timeout=0.5)
                if msg:
                    with self.altitude_lock:
                        # NED 坐标系，z 向上为负
                        self.current_x = msg.x
                        self.current_y = msg.y
                        self.current_altitude = -msg.z
            except:
                pass
    
    def get_current_altitude(self):
        """获取当前高度"""
        with self.altitude_lock:
            return self.current_altitude
    
    def send_command_long(self, command, param1=0, param2=0, param3=0, 
                          param4=0, param5=0, param6=0, param7=0):
        """发送 MAVLink 长命令"""
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command,
            0,
            float(param1), float(param2), float(param3), float(param4),
            float(param5), float(param6), float(param7)
        )
    
    def get_mode_id(self, mode_name):
        """获取模式ID - 使用标准 PX4 模式ID"""
        mode_ids = {
            'MANUAL': 0, 'ALTCTL': 1, 'POSCTL': 2, 'AUTO': 3,
            'ACRO': 4, 'OFFBOARD': 5, 'STABILIZED': 6, 'RATTITUDE': 7,
            'SIMPLE': 8, 'LAND': 9, 'TAKEOFF': 10
        }
        return mode_ids.get(mode_name)
    
    def set_mode(self, mode_name):
        """设置飞行模式"""
        mode_id = self.get_mode_id(mode_name)
        if mode_id is None:
            print(f"错误: 不支持的模式 '{mode_name}'")
            return False
        
        print(f"切换模式至: {mode_name} (ID: {mode_id})")
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
            0, 0, 0, 0, 0
        )
        
        time.sleep(1)
        return True
    
    def start_offboard(self):
        """启动 OFFBOARD 模式"""
        print("启动 OFFBOARD 模式...")
        
        # 先发送一个初始位置设定点
        for _ in range(5):
            self.master.mav.set_position_target_local_ned_send(
                0, self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,  # 只使用位置控制
                0, 0, 0,  # 位置
                0, 0, 0,  # 速度
                0, 0, 0,  # 加速度
                0, 0      # yaw, yaw_rate
            )
            time.sleep(0.1)
        
        # 切换到 OFFBOARD 模式
        self.set_mode("OFFBOARD")
        time.sleep(1)
        
        print("OFFBOARD 模式已启动")
    
    def is_armed(self):
        """检测飞控是否已解锁"""
        # 方法1: 检查 HEARTBEAT
        msg = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=0.3)
        if msg:
            if msg.base_mode & 128:
                return True
        
        # 方法2: 检查高度
        if self.get_current_altitude() > 0.1:
            return True
        
        return False

    def is_offboard_active(self):
        """检查当前是否处于 OFFBOARD 模式（兼容 PX4 自定义模式）。"""
        msg = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if not msg:
            return False

        # PX4习惯上使用 custom_mode=5 作为 OFFBOARD，非数值时也尝试比较
        mode = getattr(msg, 'custom_mode', None)
        if mode is not None:
            if isinstance(mode, str) and mode.upper() == 'OFFBOARD':
                return True
            try:
                if int(mode) == 5:
                    return True
                if int(mode) == 6:  # 一些版本的兼容值（例如PX4用6表示OFFBOARD）
                    return True
            except Exception:
                pass

        # 如果模式位显示自动控制，可能已处于飞控控制状态
        if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_AUTO_ENABLED:
            return True

        return False
    
    def arm(self):
        """解锁电机"""
        print("正在解锁...")
        
        # 发送解锁命令
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0
        )
        
        print("解锁命令已发送，等待飞控响应...")
        
        # 等待解锁完成
        for i in range(30):
            time.sleep(0.5)
            
            if self.is_armed():
                print(f"\n✅ 解锁成功！")
                return True
            
            sys.stdout.write(f"\r等待解锁... ({i+1}/30)")
            sys.stdout.flush()
        
        print("\n⚠️ 解锁检测超时")
        return True  # 继续执行
    
    def disarm(self):
        """上锁电机"""
        print("\n正在上锁...")
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, 0, 0, 0, 0, 0, 0
        )
        time.sleep(1)
        print("上锁完成")
    
    def takeoff(self, altitude_meters=2.0):
        """发送起飞命令"""
        print(f"发送起飞命令，目标高度: {altitude_meters} 米")
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0, altitude_meters
        )
        
        print("起飞命令已发送")
    
    def wait_for_altitude(self, target_altitude, timeout=30, precision=0.2):
        """等待到达目标高度 - 增强版"""
        print(f"\n等待到达目标高度 {target_altitude} 米...")
        print("=" * 50)
        
        start_time = time.time()
        stable_count = 0
        
        # 请求高度数据
        self._request_data_streams()
        
        while time.time() - start_time < timeout:
            current_alt = self.get_current_altitude()
            
            # 实时显示
            sys.stdout.write(f"\r当前高度: {current_alt:6.2f} 米  |  目标: {target_altitude:6.2f} 米")
            sys.stdout.flush()
            
            # 检查是否达到目标高度
            if current_alt >= target_altitude - precision:
                stable_count += 1
                if stable_count >= 3:
                    print(f"\n\n✅ 已到达目标高度 {target_altitude} 米")
                    return True
            else:
                stable_count = 0
            
            time.sleep(0.2)
        
        print(f"\n\n⚠️ 等待超时，当前高度: {self.get_current_altitude():.2f} 米")
        return True
    
    def land(self):
        """发送降落命令"""
        print("\n发送降落命令...")
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,
            0, 0, 0, 0, 0, 0, 0
        )
        
        print("降落命令已发送")
    
    def wait_for_landing(self, timeout=30):
        """等待降落完成"""
        print("\n等待降落完成...")
        print("=" * 50)
        
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            current_alt = self.get_current_altitude()
            sys.stdout.write(f"\r当前高度: {current_alt:6.2f} 米")
            sys.stdout.flush()
            
            if current_alt < 0.2:
                print(f"\n\n✅ 降落完成")
                time.sleep(2)
                return True
            
            time.sleep(0.2)
        
        print(f"\n\n⚠️ 降落超时，当前高度: {self.get_current_altitude():.2f} 米")
        return False
    
    def hover(self, duration_seconds):
        """悬停指定时间"""
        print(f"\n悬停 {duration_seconds} 秒...")
        print("=" * 50)
        
        for i in range(duration_seconds):
            for _ in range(10):
                current_alt = self.get_current_altitude()
                remaining = duration_seconds - i - 1
                sys.stdout.write(f"\r悬停中... 剩余 {remaining:2d} 秒  |  高度: {current_alt:6.2f} 米")
                sys.stdout.flush()
                time.sleep(0.1)
        
        print("\n\n✅ 悬停结束")
    
    def stop(self):
        """停止后台线程"""
        self.running = False


def parse_args():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(
        description='PX4 起飞控制程序 - 优化版 v6'
    )
    
    parser.add_argument('-p', '--port', type=str, default='/dev/cu.usbserial-110',
                        help='串口端口 (默认: COM3)')
    parser.add_argument('-b', '--baud', type=int, default=115200,
                        help='波特率 (默认: 57600)')
    parser.add_argument('-a', '--altitude', type=float, default=1.0,
                        help='起飞高度/米 (默认: 2.0)')
    parser.add_argument('-d', '--duration', type=int, default=5,
                        help='悬停时间/秒 (默认: 5)')
    parser.add_argument('--no-hover', action='store_true',
                        help='起飞后直接降落')
    parser.add_argument('--offboard', dest='offboard', action='store_true', default=True,
                        help='使用 OFFBOARD 模式（默认开启）')
    parser.add_argument('--no-offboard', dest='offboard', action='store_false',
                        help='不使用 OFFBOARD 模式')
    
    return parser.parse_args()

##################################################################################################
# 这部分由 pymavlink 实现，替换之前的 MAVSDK 依赖

def set_velocity_local_ned(controller: MAVLinkTakeoffController, vx: float, vy: float, vz: float):
    """通过 MAVLink 发送 Local NED 速度指令。"""
    # 类型掩码：忽略位置、加速度、偏航，只使用速度
    type_mask = 0b0000111111000111
    controller.master.mav.set_position_target_local_ned_send(
        0,
        controller.master.target_system,
        controller.master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask,
        0, 0, 0,     # x, y, z (忽略)
        vx, vy, vz,  # vx, vy, vz
        0, 0, 0,     # afx, afy, afz (忽略)
        0, 0         # yaw, yaw_rate (忽略)
    )


def run_forward_phase_pymavlink(controller: MAVLinkTakeoffController, joystick):
    """使用 pymavlink 执行前进阶段。"""
    # 前进阶段仅发送速度控制，不进行模式切换
    start_x = controller.current_x
    target_x = start_x + TARGET_FORWARD_DISTANCE
    print("\n➡️ 阶段2: 前进2米")
    print(f"目标位置: X={target_x:.2f}m")

    last_print = time.time()
    while True:
        current_x = controller.current_x
        error = target_x - current_x

        if abs(error) < 0.1:
            print(f"✅ 已到达目标: X={current_x:.2f}m")
            break

        stick = joystick.get_stick_output(error)
        vx = stick * joystick.max_vx

        if time.time() - last_print > 1.0:
            print(f"   位置: {current_x:.2f}m, 误差: {error:.2f}m, 速度: {vx:.2f}m/s")
            last_print = time.time()

        set_velocity_local_ned(controller, vx, 0, 0)
        time.sleep(0.05)

    # 在目标点停下
    for _ in range(20):
        set_velocity_local_ned(controller, 0, 0, 0)
        time.sleep(0.05)


def run_takeoff_phase(controller: MAVLinkTakeoffController, args):
    """起飞阶段：解锁、起飞、悬停（可选）。"""
    controller.arm()

    if args.offboard:
        print("OFFBOARD 起飞：高度控制 by 速度设定")
        target = args.altitude

        start_time = time.time()
        timeout_sec = 30
        offboard_lost_retries = 0

        while time.time() - start_time < timeout_sec:
            current_alt = controller.get_current_altitude()

            if not controller.is_armed():
                print("❌ 失败：解锁异常（未持续保持ARM）。请检查遥控/安全开关。")
                return False

            if not controller.is_offboard_active():
                offboard_lost_retries += 1
                print(f"❌ OFFBOARD 模式丢失 ({offboard_lost_retries}/3)，尝试恢复...")
                if offboard_lost_retries <= 3:
                    controller.start_offboard()
                    time.sleep(1)
                    continue
                print("❌ OFFBOARD 恢复失败，放弃起飞")
                return False
            else:
                offboard_lost_retries = 0

            if current_alt >= target - 0.05:
                print(f"✅ 已达到目标高度: {current_alt:.2f}m")
                break

            set_velocity_local_ned(controller, 0, 0, -0.4)  # -Z 向上
            time.sleep(0.1)

        else:
            print(f"⚠️ OFFBOARD 起飞超时 ({timeout_sec}s)，当前高度 {controller.get_current_altitude():.2f}m")
            print("  - 可能原因：飞控处于降落/锁定/无GPS定位；或 OFFBOARD 安全开关未允许运行。")
            print("  - 建议：检查飞控状态，确认状态机在OFFBOARD且已ARM。")
            return False

        # 停止上升并维持悬停
        set_velocity_local_ned(controller, 0, 0, 0)
        time.sleep(1)

        # 再确认高度是否足够
        final_alt = controller.get_current_altitude()
        if final_alt < target - 0.05:
            print(f"⚠️ 仍未达到目标高度，当前高度 {final_alt:.2f}m")
            return False
        return True

    else:
        controller.takeoff(args.altitude)
        controller.wait_for_altitude(args.altitude, timeout=40)
        return True


def run_landing_phase(controller: MAVLinkTakeoffController):
    """降落阶段：降落、等待、上锁。"""
    controller.land()
    controller.wait_for_landing(timeout=40)
    controller.disarm()


class VirtualJoystick:
    """虚拟遥控器，供前进阶段使用。"""

    def __init__(self):
        self.deadzone = 0.05
        self.slowdown_zone = 0.1
        self.max_vx = 0.4
        self.max_vy = 0.4
        self.max_vz_up = 0.5
        self.max_vz_down = 0.3

    def get_stick_output(self, error):
        if abs(error) < self.deadzone:
            return 0.0
        if abs(error) < self.slowdown_zone:
            ratio = abs(error) / self.slowdown_zone
            return math.copysign(ratio * 0.3, error)
        return math.copysign(1.0, error)


def main():
    args = parse_args()

    print("============================================================")
    print("PX4 起飞控制程序 - 优化版 v6")
    print(f"端口: {args.port} | 波特率: {args.baud}")
    print(f"目标高度: {args.altitude} m | 悬停时间: {args.duration} s")
    print("============================================================")

    controller = MAVLinkTakeoffController(args.port, args.baud)
    joystick = VirtualJoystick()

    try:
        # 若选择 OFFBOARD，则启动一次模式（全程一致）
        if args.offboard:
            controller.start_offboard()

        # 起飞阶段
        if not run_takeoff_phase(controller, args):
            print("❌ 起飞失败，执行安全降落。")
            run_landing_phase(controller)
            return

        # if hover allowed, 先悬停
        if not args.no_hover:
            controller.hover(args.duration)

            # 前进阶段（pymavlink）
            run_forward_phase_pymavlink(controller, joystick)

        # 降落阶段
        run_landing_phase(controller)

    except KeyboardInterrupt:
        print("\n⚠️ 用户中断，紧急降落")
        controller.land()
        controller.wait_for_landing(timeout=20)
        controller.disarm()

    except Exception as e:
        print(f"❌ 错误: {e}")

    finally:
        controller.stop()
        controller.master.close()
        print("连接已关闭")


if __name__ == '__main__':
    main()

