#!/usr/bin/env python3
"""
PX4 起飞控制程序 - 修复版 v7
修复 OFFBOARD 模式丢失问题：使用独立线程持续发送设定点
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
        print(f"正在连接飞控: {connection_string}")
        
        if connection_string.startswith('udp:'):
            self.master = mavutil.mavlink_connection(connection_string)
        else:
            self.master = mavutil.mavlink_connection(connection_string, baud=baud)
        
        print("等待心跳包...")
        self.master.wait_heartbeat()
        print(f"连接成功！系统: {self.master.target_system}, 组件: {self.master.target_component}")
        
        # 当前状态缓存（NED）
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_altitude = 0.0
        self.state_lock = threading.Lock()
        
        # 设定点控制（用于持续发送）
        self.setpoint_vx = 0.0
        self.setpoint_vy = 0.0
        self.setpoint_vz = 0.0  # NED: 负值向上
        self.setpoint_active = False
        self.setpoint_lock = threading.Lock()
        
        # 运行标志
        self.running = True
        
        # 启动后台线程
        self.monitor_thread = threading.Thread(target=self._monitor_state, daemon=True)
        self.monitor_thread.start()
        
        # 启动设定点发送线程（关键！保持 >2Hz）
        self.setpoint_thread = threading.Thread(target=self._send_setpoint_loop, daemon=True)
        self.setpoint_thread.start()
        
        # 请求数据流
        self._request_data_streams()
        time.sleep(2)
    
    def _send_setpoint_loop(self):
        """🔴 关键：独立线程以 20Hz 持续发送设定点，维持 OFFBOARD 模式"""
        while self.running:
            with self.setpoint_lock:
                vx, vy, vz = self.setpoint_vx, self.setpoint_vy, self.setpoint_vz
                active = self.setpoint_active
            
            if active:
                self._send_velocity_setpoint(vx, vy, vz)
            
            # 20Hz = 0.05秒间隔，远高于 PX4 要求的 2Hz
            time.sleep(0.05)
    
    def _send_velocity_setpoint(self, vx, vy, vz):
        """发送速度设定点"""
        type_mask = 0b0000111111000111  # 只使用速度
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms (0 = 立即)
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0, 0, 0,     # x, y, z (忽略)
            vx, vy, vz,  # vx, vy, vz (m/s)
            0, 0, 0,     # 加速度 (忽略)
            0, 0         # yaw, yaw_rate (忽略)
        )
    
    def set_velocity(self, vx, vy, vz):
        """设置目标速度（由控制逻辑调用，实际发送由后台线程完成）"""
        with self.setpoint_lock:
            self.setpoint_vx = vx
            self.setpoint_vy = vy
            self.setpoint_vz = vz
    
    def enable_setpoints(self):
        """启用设定点发送"""
        with self.setpoint_lock:
            self.setpoint_active = True
    
    def disable_setpoints(self):
        """禁用设定点发送"""
        with self.setpoint_lock:
            self.setpoint_active = False
    
    def _monitor_state(self):
        """后台线程持续获取飞控状态"""
        while self.running:
            try:
                msg = self.master.recv_match(type=['GLOBAL_POSITION_INT', 'LOCAL_POSITION_NED', 'HEARTBEAT'], 
                                             blocking=True, timeout=0.5)
                if not msg:
                    continue
                
                with self.state_lock:
                    if msg.get_type() == 'GLOBAL_POSITION_INT':
                        self.current_altitude = msg.relative_alt / 1000.0
                    elif msg.get_type() == 'LOCAL_POSITION_NED':
                        self.current_x = msg.x
                        self.current_y = msg.y
                        self.current_altitude = -msg.z
                    elif msg.get_type() == 'HEARTBEAT':
                        self._last_heartbeat = time.time()
                        self._is_armed = bool(msg.base_mode & 128)
                        self._custom_mode = getattr(msg, 'custom_mode', None)
            except Exception as e:
                pass
    
    def get_current_altitude(self):
        with self.state_lock:
            return self.current_altitude
    
    def get_current_position(self):
        with self.state_lock:
            return self.current_x, self.current_y, self.current_altitude
    
    def is_armed(self):
        with self.state_lock:
            return getattr(self, '_is_armed', False)
    
    def is_offboard_active(self):
        """检查 OFFBOARD 模式（custom_mode=5 或 6）"""
        with self.state_lock:
            mode = getattr(self, '_custom_mode', None)
            if mode is None:
                return False
            if isinstance(mode, str) and mode.upper() == 'OFFBOARD':
                return True
            try:
                return int(mode) in [5, 6]
            except:
                return False
    
    def _request_data_streams(self):
        """请求数据流"""
        for stream_id, rate in [(mavutil.mavlink.MAV_DATA_STREAM_POSITION, 10),
                                (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 10)]:
            self.master.mav.request_data_stream_send(
                self.master.target_system,
                self.master.target_component,
                stream_id,
                1, rate
            )
    
    def send_command_long(self, command, param1=0, param2=0, param3=0, 
                          param4=0, param5=0, param6=0, param7=0):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command, 0,
            float(param1), float(param2), float(param3), float(param4),
            float(param5), float(param6), float(param7)
        )
    
    def set_mode(self, mode_name):
        mode_ids = {
            'MANUAL': 0, 'ALTCTL': 1, 'POSCTL': 2, 'AUTO': 3,
            'ACRO': 4, 'OFFBOARD': 5, 'STABILIZED': 6, 'RATTITUDE': 7,
            'SIMPLE': 8, 'LAND': 9, 'TAKEOFF': 10
        }
        mode_id = mode_ids.get(mode_name)
        if mode_id is None:
            print(f"错误: 不支持的模式 '{mode_name}'")
            return False
        
        print(f"切换模式至: {mode_name} (ID: {mode_id})")
        self.send_command_long(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                               mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                               mode_id)
        time.sleep(1)
        return True
    
    def start_offboard(self):
        """启动 OFFBOARD 模式"""
        print("启动 OFFBOARD 模式...")
        
        # 🔴 关键：先启用设定点发送（至少1秒），再切换模式
        print("发送初始设定点（预热 2 秒）...")
        self.set_velocity(0, 0, 0)
        self.enable_setpoints()
        time.sleep(2)  # 必须 > 1秒，让 PX4 识别到持续流 [^14^]
        
        # 切换到 OFFBOARD 模式
        if not self.set_mode("OFFBOARD"):
            self.disable_setpoints()
            return False
        
        # 验证模式切换成功
        for i in range(10):
            if self.is_offboard_active():
                print("✅ OFFBOARD 模式已激活")
                return True
            time.sleep(0.5)
        
        print("⚠️ OFFBOARD 模式切换可能失败，但继续尝试...")
        return True
    
    def arm(self):
        """解锁电机"""
        print("正在解锁...")
        self.send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        
        for i in range(30):
            time.sleep(0.5)
            if self.is_armed():
                print(f"\n✅ 解锁成功！")
                return True
            sys.stdout.write(f"\r等待解锁... ({i+1}/30)")
            sys.stdout.flush()
        
        print("\n⚠️ 解锁检测超时，但继续执行")
        return True
    
    def disarm(self):
        print("\n正在上锁...")
        self.send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        time.sleep(1)
        print("上锁完成")
    
    def land(self):
        print("\n发送降落命令...")
        self.send_command_long(mavutil.mavlink.MAV_CMD_NAV_LAND)
        self.disable_setpoints()  # 降落后停止发送设定点
        time.sleep(1)
    
    def stop(self):
        self.running = False
        self.disable_setpoints()


class VirtualJoystick:
    def __init__(self):
        self.deadzone = 0.05
        self.slowdown_zone = 0.5  # 提前减速距离
        self.max_vx = 0.5  # 稍微提高速度
    
    def get_stick_output(self, error):
        if abs(error) < self.deadzone:
            return 0.0
        if abs(error) < self.slowdown_zone:
            # 线性减速
            ratio = abs(error) / self.slowdown_zone
            return math.copysign(max(ratio * self.max_vx, 0.1), error)
        return math.copysign(self.max_vx, error)


def run_takeoff_phase(controller, target_altitude):
    """使用速度控制起飞"""
    print(f"\n🚁 起飞阶段，目标高度: {target_altitude}m")
    
    start_time = time.time()
    timeout = 30
    
    while time.time() - start_time < timeout:
        current_alt = controller.get_current_altitude()
        
        # 检查解锁状态
        if not controller.is_armed():
            print("❌ 解锁丢失，中止")
            return False
        
        # 检查 OFFBOARD 状态（现在由后台线程维持，应该稳定）
        if not controller.is_offboard_active():
            print("⚠️ OFFBOARD 丢失，尝试恢复...")
            controller.set_mode("OFFBOARD")
            time.sleep(0.5)
            continue
        
        # 计算垂直速度（简单 P 控制）
        error = target_altitude - current_alt
        if error <= 0.05:  # 到达目标
            print(f"✅ 到达目标高度: {current_alt:.2f}m")
            controller.set_velocity(0, 0, 0)  # 停止上升，保持悬停
            return True
        
        # 限制上升速度 0.5 m/s（NED: -Z 向上）
        vz = -min(error * 0.5, 0.5)
        controller.set_velocity(0, 0, vz)
        
        sys.stdout.write(f"\r高度: {current_alt:.2f}m / {target_altitude}m | vz: {vz:.2f}m/s")
        sys.stdout.flush()
        time.sleep(0.1)  # 控制逻辑 10Hz，但设定点由后台线程 20Hz 发送
    
    print(f"\n⚠️ 起飞超时，当前高度: {controller.get_current_altitude():.2f}m")
    return False


def run_forward_phase(controller, joystick):
    """前进阶段"""
    start_x = controller.current_x
    target_x = start_x + TARGET_FORWARD_DISTANCE
    
    print(f"\n➡️ 前进阶段，目标 X: {target_x:.2f}m")
    
    last_print = time.time()
    start_time = time.time()
    timeout = 30
    
    while time.time() - start_time < timeout:
        current_x, _, _ = controller.get_current_position()
        error = target_x - current_x
        
        if abs(error) < 0.1:
            print(f"\n✅ 到达目标位置: X={current_x:.2f}m")
            controller.set_velocity(0, 0, 0)
            return True
        
        stick = joystick.get_stick_output(error)
        vx = stick
        
        controller.set_velocity(vx, 0, 0)  # 只前进，保持高度
        
        if time.time() - last_print > 1.0:
            print(f"   位置: {current_x:.2f}m, 误差: {error:.2f}m, 速度: {vx:.2f}m/s")
            last_print = time.time()
        
        time.sleep(0.05)  # 20Hz 控制
    
    print("\n⚠️ 前进超时")
    controller.set_velocity(0, 0, 0)
    return False


def run_hover_phase(controller, duration):
    """悬停阶段"""
    print(f"\n⏸️ 悬停 {duration} 秒...")
    controller.set_velocity(0, 0, 0)  # 零速度保持位置
    
    for i in range(duration * 10):
        alt = controller.get_current_altitude()
        remaining = duration - i/10
        sys.stdout.write(f"\r悬停中... 剩余 {remaining:.1f}s | 高度: {alt:.2f}m")
        sys.stdout.flush()
        time.sleep(0.1)


def run_landing_phase(controller):
    """降落阶段"""
    print("\n🛬 降落阶段")
    controller.land()
    
    # 降落过程中继续发送零速度（可选，但 PX4 LAND 模式会接管）
    for i in range(60):  # 最多 30 秒
        alt = controller.get_current_altitude()
        sys.stdout.write(f"\r高度: {alt:.2f}m")
        sys.stdout.flush()
        
        if alt < 0.2:
            print("\n✅ 降落完成")
            time.sleep(2)
            controller.disarm()
            return True
        
        time.sleep(0.5)
    
    print("\n⚠️ 降落超时")
    controller.disarm()
    return False


def main():
    parser = argparse.ArgumentParser(description='PX4 起飞控制程序 - 修复版 v7')
    parser.add_argument('-p', '--port', type=str, default='/dev/cu.usbserial-110')
    parser.add_argument('-b', '--baud', type=int, default=115200)
    parser.add_argument('-a', '--altitude', type=float, default=1.0)
    parser.add_argument('-d', '--duration', type=int, default=5)
    parser.add_argument('--no-hover', action='store_true')
    args = parser.parse_args()
    
    print("=" * 60)
    print("PX4 起飞控制程序 - 修复版 v7 (OFFBOARD 丢失修复)")
    print(f"端口: {args.port} | 波特率: {args.baud}")
    print(f"目标高度: {args.altitude}m | 悬停: {'无' if args.no_hover else f'{args.duration}s'}")
    print("关键修复: 独立 20Hz 设定点发送线程")
    print("=" * 60)
    
    controller = MAVLinkTakeoffController(args.port, args.baud)
    joystick = VirtualJoystick()
    
    try:
        # 启动 OFFBOARD（包含预热阶段）
        if not controller.start_offboard():
            print("❌ 无法启动 OFFBOARD 模式")
            return
        
        # 解锁
        if not controller.arm():
            print("❌ 解锁失败")
            return
        
        # 起飞
        if not run_takeoff_phase(controller, args.altitude):
            print("❌ 起飞失败，执行降落")
            run_landing_phase(controller)
            return
        
        # 悬停
        if not args.no_hover:
            run_hover_phase(controller, args.duration)
            
            # 前进
            run_forward_phase(controller, joystick)
        
        # 降落
        run_landing_phase(controller)
        
    except KeyboardInterrupt:
        print("\n⚠️ 用户中断，紧急降落...")
        controller.set_velocity(0, 0, -0.3)  # 缓慢下降
        time.sleep(3)
        controller.land()
        controller.disarm()
    except Exception as e:
        print(f"\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        controller.stop()
        controller.master.close()
        print("连接已关闭")


if __name__ == '__main__':
    main()