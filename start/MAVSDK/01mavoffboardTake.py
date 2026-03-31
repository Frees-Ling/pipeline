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
import argparse
import threading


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
        
        # 当前高度缓存
        self.current_altitude = 0.0
        self.altitude_lock = threading.Lock()
        
        # 启动高度监听线程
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
                
                # 备用：从 LOCAL_POSITION_NED 获取高度
                msg = self.master.recv_match(type='LOCAL_POSITION_NED', 
                                             blocking=True, timeout=0.5)
                if msg:
                    with self.altitude_lock:
                        # NED 坐标系，z 向上为负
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
    
    parser.add_argument('-p', '--port', type=str, default='COM3',
                        help='串口端口 (默认: COM3)')
    parser.add_argument('-b', '--baud', type=int, default=57600,
                        help='波特率 (默认: 57600)')
    parser.add_argument('-a', '--altitude', type=float, default=2.0,
                        help='起飞高度/米 (默认: 2.0)')
    parser.add_argument('-d', '--duration', type=int, default=5,
                        help='悬停时间/秒 (默认: 5)')
    parser.add_argument('--no-hover', action='store_true',
                        help='起飞后直接降落')
    parser.add_argument('--offboard', action='store_true',
                        help='使用 OFFBOARD 模式')
    
    return parser.parse_args()


def main():
    args = parse_args()
    
    print("=" * 60)
    print("PX4 起飞控制程序 - 优化版 v6")
    print(f"端口: {args.port} | 波特率: {args.baud}")
    print(f"目标高度: {args.altitude} 米 | 悬停时间: {args.duration} 秒")
    if args.offboard:
        print("使用 OFFBOARD 模式")
    print("=" * 60)
    
    controller = MAVLinkTakeoffController(args.port, args.baud)
    
    try:
        # 1. 显示初始高度
        time.sleep(1)
        print(f"初始高度: {controller.get_current_altitude():.2f} 米")
        
        # 2. 如果使用 OFFBOARD 模式
        if args.offboard:
            controller.start_offboard()
        else:
            # 切换到 POSCTL 模式
            controller.set_mode("POSCTL")
        
        # 3. 解锁
        controller.arm()
        
        # 4. 起飞
        controller.takeoff(args.altitude)
        
        # 5. 等待到达目标高度
        controller.wait_for_altitude(args.altitude, timeout=35)
        
        # 6. 悬停
        if not args.no_hover and args.duration > 0:
            controller.hover(args.duration)
        
        # 7. 降落
        controller.land()
        
        # 8. 等待降落完成
        controller.wait_for_landing(timeout=20)
        
        # 9. 上锁
        controller.disarm()
        
        print("\n" + "=" * 60)
        print("✅ 飞行任务完成！")
        print("=" * 60)
        
    except KeyboardInterrupt:
        print("\n⚠️ 用户中断，紧急降落...")
        try:
            controller.land()
            time.sleep(5)
            controller.disarm()
        except:
            pass
    except Exception as e:
        print(f"\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        controller.stop()
        controller.master.close()
        print("连接已关闭")


if __name__ == "__main__":
    main()