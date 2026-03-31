#!/usr/bin/env python3
"""
PX4 起飞控制程序 - 优化版 v6

说明:
  本脚本通过 MAVLink 与飞控通信，完成起飞、悬停、前进、降落等流程。
  仅作结构优化与可读性提升，不引入新飞行逻辑或功能。

使用方法:
    python 01mavoffboardTake.py -p /dev/cu.usbserial-130 -b 115200 -a 1.3

依赖:
    pymavlink, mavsdk
"""

from __future__ import annotations

import argparse
import asyncio
import math
import sys
import threading
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityNedYaw
from mavsdk.telemetry import LandedState
from pymavlink import mavutil


# -----------------------------------------------------------------------------
# 常量
# -----------------------------------------------------------------------------
DEFAULT_PORT = '/dev/cu.usbserial-130'
DEFAULT_BAUD = 115200
DEFAULT_ALTITUDE = 1.0
DEFAULT_HOVER_DURATION = 5
TARGET_FORWARD_DISTANCE = 2.0


class MAVLinkTakeoffController:
    """MAVLink 起飞控制器 (PX4)"""

    MODE_MAP = {
        'MANUAL': 0,
        'ALTCTL': 1,
        'POSCTL': 2,
        'AUTO': 3,
        'ACRO': 4,
        'OFFBOARD': 5,
        'STABILIZED': 6,
        'RATTITUDE': 7,
        'SIMPLE': 8,
        'LAND': 9,
        'TAKEOFF': 10,
    }

    def __init__(self, connection_string: str, baud: int = DEFAULT_BAUD):
        """建立与飞控的 MAVLink 连接，并启动高度监听线程。"""
        self.connection_string = connection_string
        self.baud = baud
        self.current_altitude = 0.0
        self.running = True
        self.altitude_lock = threading.Lock()

        self.master = self._connect_mavlink()
        self._request_data_streams()

        self.altitude_thread = threading.Thread(
            target=self._monitor_altitude, daemon=True
        )
        self.altitude_thread.start()

        # 启动后的稳定等待
        time.sleep(2)

    def _connect_mavlink(self):
        print(f"正在连接飞控: {self.connection_string} (baud={self.baud})")
        if self.connection_string.startswith('udp:'):
            master = mavutil.mavlink_connection(self.connection_string)
        else:
            master = mavutil.mavlink_connection(self.connection_string, baud=self.baud)

        print("等待心跳包...")
        master.wait_heartbeat()
        print(
            f"连接成功: system={master.target_system}, component={master.target_component}"
        )
        return master

    def _request_data_streams(self):
        """请求必要的数据流，用于位置/高度更新。"""
        for stream_id in (mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                          mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS):
            self.master.mav.request_data_stream_send(
                self.master.target_system,
                self.master.target_component,
                stream_id,
                1,
                10,
            )

    def _monitor_altitude(self):
        """线程函数: 循环读取高度数据并更新缓存。"""
        while self.running:
            try:
                msg = self.master.recv_match(
                    type='GLOBAL_POSITION_INT', blocking=True, timeout=0.5
                )
                if msg:
                    with self.altitude_lock:
                        self.current_altitude = msg.relative_alt / 1000.0
                    continue

                msg = self.master.recv_match(
                    type='LOCAL_POSITION_NED', blocking=True, timeout=0.5
                )
                if msg:
                    with self.altitude_lock:
                        self.current_altitude = -msg.z
            except Exception:
                # 忽略临时通信错误，继续尝试
                continue

    def get_current_altitude(self) -> float:
        """返回最后一次读取的高度值（米）。"""
        with self.altitude_lock:
            return self.current_altitude

    def send_command_long(self, command, *params):
        """通用 MAV_CMD_LONG 发送辅助接口。"""
        params = list(params) + [0] * (7 - len(params))
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command,
            0,
            float(params[0]),
            float(params[1]),
            float(params[2]),
            float(params[3]),
            float(params[4]),
            float(params[5]),
            float(params[6]),
        )

    def set_mode(self, mode_name: str) -> bool:
        """切换飞行模式，支持 PX4 自定义模式名称。"""
        mode_id = self.MODE_MAP.get(mode_name)
        if mode_id is None:
            print(f"错误: 不支持的飞行模式 '{mode_name}'")
            return False

        print(f"切换模式 -> {mode_name} (ID={mode_id})")
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
            0,
            0,
            0,
            0,
            0,
        )

        time.sleep(1)
        return True

    def is_armed(self) -> bool:
        """判断电机是否已经解锁。"""
        msg = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=0.3)
        if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            return True

        if self.get_current_altitude() > 0.1:
            return True

        return False

    def arm(self, max_attempts=30) -> bool:
        """发送解锁命令，并等待确认。"""
        print("发送解锁指令...")
        self.send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

        for attempt in range(1, max_attempts + 1):
            time.sleep(0.5)
            if self.is_armed():
                print("✅ 飞机已解锁")
                return True
            sys.stdout.write(f"\r解锁中... ({attempt}/{max_attempts})")
            sys.stdout.flush()

        print("\n⚠️ 解锁超时，继续执行后续步骤")
        return False

    def disarm(self):
        """发送上锁命令。"""
        print("发送上锁指令...")
        self.send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        time.sleep(1)
        print("✅ 飞机已上锁")

    def takeoff(self, altitude_meters: float = DEFAULT_ALTITUDE):
        """发起自动起飞命令。"""
        print(f"起飞到高度: {altitude_meters} 米")
        self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            altitude_meters,
        )

    def wait_for_altitude(self, target_altitude: float, timeout=30, precision=0.2) -> bool:
        """循环检查高度，直到达到目标或超时。"""
        print(f"等待高度达到 {target_altitude:.2f} 米")
        start_time = time.time()
        stable_count = 0

        while time.time() - start_time < timeout:
            current_alt = self.get_current_altitude()
            sys.stdout.write(
                f"\r当前高度 {current_alt:.2f} m | 目标 {target_altitude:.2f} m"
            )
            sys.stdout.flush()

            if current_alt >= target_altitude - precision:
                stable_count += 1
                if stable_count >= 3:
                    print("\n✅ 已达到目标高度")
                    return True
            else:
                stable_count = 0

            time.sleep(0.2)

        print(f"\n⚠️ 等待高度超时: {self.get_current_altitude():.2f} 米")
        return False

    def land(self):
        """发起自动降落命令。"""
        print("发送降落指令")
        self.send_command_long(mavutil.mavlink.MAV_CMD_NAV_LAND)

    def wait_for_landing(self, timeout=30) -> bool:
        """循环检查高度，判断是否已降落地面。"""
        print("等待降落完成")
        start_time = time.time()
        while time.time() - start_time < timeout:
            current_alt = self.get_current_altitude()
            sys.stdout.write(f"\r当前高度 {current_alt:.2f} m")
            sys.stdout.flush()

            if current_alt < 0.2:
                print("\n✅ 降落完成")
                time.sleep(2)
                return True

            time.sleep(0.2)

        print(f"\n⚠️ 降落超时，目前高度 {self.get_current_altitude():.2f} m")
        return False

    def hover(self, duration_seconds: int):
        """保持当前位置悬停指定时长。仅显示状态，不发送额外导航命令。"""
        print(f"悬停 {duration_seconds} 秒")
        for t in range(duration_seconds):
            sys.stdout.write(f"\r悬停: {t + 1}/{duration_seconds} 秒")
            sys.stdout.flush()
            time.sleep(1)
        print("\n✅ 悬停完成")

    def start_offboard(self):
        """初始化并切换到 OFFBOARD 模式。"""
        print("启动 OFFBOARD 模式")

        for _ in range(5):
            self.master.mav.set_position_target_local_ned_send(
                0,
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            time.sleep(0.1)

        self.set_mode('OFFBOARD')
        print("✅ OFFBOARD 已启动")

    def stop(self):
        """停止后台线程，关闭 MAVLink 连接前调用。"""
        self.running = False
        if self.altitude_thread.is_alive():
            self.altitude_thread.join(timeout=1)

    def close(self):
        """关闭连接。"""
        self.stop()
        if hasattr(self, 'master') and self.master is not None:
            self.master.close()


class VirtualJoystick:
    """虚拟杆量生成器，用于 OFFBOARD 速度控制。"""

    def __init__(self):
        self.deadzone = 0.05
        self.slowdown_zone = 0.1
        self.max_vx = 0.4
        self.max_vy = 0.4
        self.max_vz_up = 0.5
        self.max_vz_down = 0.3

    def get_stick_output(self, error: float) -> float:
        """根据误差返回比例杆量。"""
        if abs(error) < self.deadzone:
            return 0.0

        if abs(error) < self.slowdown_zone:
            ratio = abs(error) / self.slowdown_zone
            return math.copysign(ratio * 0.3, error)

        return math.copysign(1.0, error)


def parse_args():
    """解析命令行参数。"""
    parser = argparse.ArgumentParser(
        description='PX4 起飞控制程序 - 优化版 v6'
    )

    parser.add_argument('-p', '--port', type=str, default=DEFAULT_PORT,
                        help='串口/UDP 连接地址 (默认: /dev/cu.usbserial-130)')
    parser.add_argument('-b', '--baud', type=int, default=DEFAULT_BAUD,
                        help='串口波特率 (默认: 115200)')
    parser.add_argument('-a', '--altitude', type=float, default=DEFAULT_ALTITUDE,
                        help='目标起飞高度 (米)')
    parser.add_argument('-d', '--duration', type=int, default=DEFAULT_HOVER_DURATION,
                        help='悬停时间 (秒)')
    parser.add_argument('--no-hover', action='store_true',
                        help='起飞后不悬停，直接执行降落')
    parser.add_argument('--offboard', dest='offboard', action='store_true', default=True,
                        help='启用 OFFBOARD 模式（默认启用）')
    parser.add_argument('--no-offboard', dest='offboard', action='store_false',
                        help='不启用 OFFBOARD，使用POSCTL起飞.')

    return parser.parse_args()


async def telemetry_updater(drone: System, current_state: dict, running_flag: list):
    """异步更新 NED 位置数据，用于前进控制。"""
    async for pos in drone.telemetry.position_velocity_ned():
        if not running_flag[0]:
            break

        current_state['x'] = pos.position.north_m
        current_state['y'] = pos.position.east_m
        current_state['z'] = pos.position.down_m


async def forward_motion_phase(drone: System, joystick: VirtualJoystick, current_state: dict):
    """执行阶段2: 前进目标距离。"""
    target_x = current_state['x'] + TARGET_FORWARD_DISTANCE
    print(f"阶段2: 前进 {TARGET_FORWARD_DISTANCE} 米, 目标北向坐标: {target_x:.2f}m")

    last_print = time.time()
    while True:
        current_x = current_state['x']
        error = target_x - current_x

        if abs(error) < 0.1:
            print(f"✅ 已到达前进目标, 当前 X={current_x:.2f}m")
            break

        stick = joystick.get_stick_output(error)
        vx = stick * joystick.max_vx

        if time.time() - last_print > 1.0:
            print(f"  当前 X={current_x:.2f}m, 误差={error:.2f}m, 目标速度={vx:.2f}m/s")
            last_print = time.time()

        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, 0, 0, 0))
        await asyncio.sleep(0.05)

    # 位置稳定
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)


def execute_takeoff_mission(controller: MAVLinkTakeoffController, args):
    """执行起飞任务（MAVLink 模式控制）。"""
    print("任务开始: 起飞 -> 悬停")

    time.sleep(1)
    print(f"当前高度: {controller.get_current_altitude():.2f} m")

    if args.offboard:
        controller.start_offboard()
    else:
        controller.set_mode('POSCTL')

    controller.arm()
    controller.takeoff(args.altitude)
    controller.wait_for_altitude(args.altitude, timeout=35)

    if not args.no_hover and args.duration > 0:
        controller.hover(args.duration)

    print("阶段1完成: 起飞与悬停完成")



async def main():
    args = parse_args()

    print('=' * 60)
    print('PX4 起飞控制程序 - 优化版 v6')
    print(f'端口: {args.port} | 波特率: {args.baud}')
    print(f'目标高度: {args.altitude} m | 悬停时间: {args.duration} s')
    print('OFFBOARD 模式: 已启用' if args.offboard else 'OFFBOARD 模式: 未启用')
    print('=' * 60)

    controller = MAVLinkTakeoffController(args.port, args.baud)

    try:
        execute_takeoff_mission(controller, args)

        if not args.no_hover:
            drone = System()
            await drone.connect(system_address=args.port)

            joystick = VirtualJoystick()
            current_state = {'x': 0.0, 'y': 0.0, 'z': 0.0}
            running_flag = [True]

            telemetry_task = asyncio.create_task(
                telemetry_updater(drone, current_state, running_flag)
            )
            await asyncio.sleep(0.5)

            print(f"当前参考点: x={current_state['x']:.2f}, y={current_state['y']:.2f}")

            # 发送初始 setpoint，以便 Offboard 启动
            print("发送初始setpoint...")
            for _ in range(100):
                await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                await asyncio.sleep(0.02)

            try:
                await drone.offboard.start()
                print("✅ MAVSDK Offboard 已启动")
            except OffboardError as e:
                print(f"❌ MAVSDK Offboard 启动失败: {e}")
                running_flag[0] = False
                telemetry_task.cancel()
                raise

            await forward_motion_phase(drone, joystick, current_state)

            # 停止前进阶段的 offboard 控制
            try:
                await drone.offboard.stop()
                print("✅ MAVSDK Offboard 已停止")
            except Exception:
                pass

            running_flag[0] = False
            telemetry_task.cancel()

        # 最终降落（MAVLink），无论是否走前进阶段
        controller.land()
        controller.wait_for_landing(timeout=20)
        controller.disarm()

        print("任务完成: 起飞-前进-降落流程结束")

    except KeyboardInterrupt:
        print('\n⚠️  用户中断，尝试安全降落')
        try:
            controller.land()
            time.sleep(5)
            controller.disarm()
        except Exception:
            pass

    except Exception as exc:
        print('\n❌ 发生异常: ', exc)

    finally:
        controller.close()
        print('已关闭连接')


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except Exception as e:
        print('程序退出，错误: ', e)
