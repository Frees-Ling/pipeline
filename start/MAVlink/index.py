#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
使用Python + MAVLink直接控制PX4飞控的无人机起飞、悬停、降落
"""
from pymavlink import mavutil
import time

# -------------------------- 核心配置 --------------------------
# 连接飞控：根据实际连接方式修改（串口/USB）
# 串口示例：'/dev/ttyUSB0'（USB转串口）、'/dev/ttyAMA0'（树莓派硬件串口）
# 波特率需与PX4飞控配置一致（默认57600或921600）
connection_string = '/dev/ttyUSB0'
baud_rate = 57600

# 飞行参数
TARGET_ALTITUDE = 1  # 目标高度（米）
HOVER_TIME = 10      # 悬停时间（秒）

# -------------------------- 核心函数 --------------------------
def connect_to_pixhawk(connection_string, baud_rate):
    """连接到PX4飞控，返回MAVLink连接对象"""
    print(f"正在连接飞控：{connection_string} @ {baud_rate}...")
    master = mavutil.mavlink_connection(
        connection_string,
        baud=baud_rate
    )
    
    # 等待飞控心跳（确认连接成功）
    master.wait_heartbeat()
    print(f"✅ 飞控连接成功！系统ID: {master.target_system}, 组件ID: {master.target_component}")
    return master

def arm_drone(master):
    """解锁无人机"""
    print("🔓 正在解锁无人机...")
    # 发送解锁指令
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,          # 确认
        1,          # 参数1：1=解锁，0=上锁
        0, 0, 0, 0, 0, 0  # 其余参数留空
    )
    
    # 等待解锁成功
    while not master.motors_armed():
        master.wait_heartbeat()
        time.sleep(0.5)
    print("✅ 无人机已解锁！")

def takeoff(master, altitude):
    """控制无人机起飞到指定高度"""
    print(f"✈️ 正在起飞到 {altitude} 米...")
    # 发送起飞指令（MAV_CMD_NAV_TAKEOFF）
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,          # 确认
        0, 0, 0, 0, # 保留参数
        0, 0,       # 纬度、经度（留空，原地起飞）
        altitude    # 高度（米）
    )
    
    # 等待到达目标高度
    while True:
        # 获取当前高度（相对高度）
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        current_alt = msg.relative_alt / 1000.0  # 原始值是毫米，转换为米
        print(f"当前高度：{current_alt:.1f} 米 (目标：{altitude} 米)", end='\r')
        
        # 高度误差在0.2米内视为到达
        if abs(current_alt - altitude) < 0.2:
            print("\n✅ 已到达目标高度！")
            break
        time.sleep(0.5)

def land_drone(master):
    """控制无人机降落"""
    print("🛬 正在降落...")
    # 发送降落指令（MAV_CMD_NAV_LAND）
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,          # 确认
        0, 0, 0, 0, # 保留参数
        0, 0, 0     # 纬度、经度、高度（留空，原地降落）
    )
    
    # 等待降落完成（高度接近0）
    while True:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        current_alt = msg.relative_alt / 1000.0
        print(f"当前高度：{current_alt:.1f} 米 (降落中)", end='\r')
        
        if current_alt < 0.1:  # 高度低于0.1米视为降落完成
            print("\n✅ 降落完成！")
            break
        time.sleep(0.5)

def disarm_drone(master):
    """上锁无人机"""
    print("🔒 正在上锁无人机...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0, 0, 0, 0, 0, 0, 0
    )
    
    while master.motors_armed():
        master.wait_heartbeat()
        time.sleep(0.5)
    print("✅ 无人机已上锁！")

# -------------------------- 主程序 --------------------------
if __name__ == "__main__":
    try:
        # 1. 连接飞控
        master = connect_to_pixhawk(connection_string, baud_rate)
        
        # 2. 解锁无人机
        arm_drone(master)
        
        # 3. 起飞到目标高度
        takeoff(master, TARGET_ALTITUDE)
        
        # 4. 悬停指定时间
        print(f"⏳ 悬停 {HOVER_TIME} 秒...")
        time.sleep(HOVER_TIME)
        
        # 5. 降落
        land_drone(master)
        
        # 6. 上锁
        disarm_drone(master)
        
        print("🎉 飞行任务完成！")
        
    except Exception as e:
        print(f"❌ 出错了：{e}")
        # 异常时尝试上锁
        if 'master' in locals():
            disarm_drone(master)