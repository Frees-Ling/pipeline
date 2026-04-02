#!/usr/bin/env python3
"""
简单的 NED 控制示例 - 适用于室内光流定位
增加偏航角控制功能
"""

import asyncio
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, OffboardError


class SimpleNEDControl:
    """简单的 NED 控制类"""
    
    def __init__(self, port="/dev/cu.usbserial-110", baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.drone = System()
        self.initial_yaw = 0.0
        self.current_north = 0.0
        self.current_east = 0.0
        self.current_height = 0.0
        
    async def connect(self):
        """连接到无人机（室内版本，不依赖GPS）"""
        connection_string = f"serial://{self.port}:{self.baudrate}"
        print(f"正在连接: {connection_string}")
        
        await self.drone.connect(system_address=connection_string)
        
        # 等待连接
        connected = False
        for _ in range(30):
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    print("✓ 无人机已连接")
                    connected = True
                    break
            if connected:
                break
            await asyncio.sleep(0.5)
        
        if not connected:
            print("连接超时")
            raise Exception("连接超时")
        
        # 等待系统就绪 - 只检查本地定位
        print("等待系统就绪（室内模式，不需要GPS）...")
        
        start_time = asyncio.get_event_loop().time()
        timeout = 30
        
        while asyncio.get_event_loop().time() - start_time < timeout:
            try:
                async for health in self.drone.telemetry.health():
                    if health.is_local_position_ok:
                        print("✓ 本地定位就绪")
                        print(f"  陀螺仪校准: {health.is_gyrometer_calibration_ok}")
                        print(f"  加速度计: {health.is_accelerometer_calibration_ok}")
                        print(f"  磁力计: {health.is_magnetometer_calibration_ok}")
                        print(f"  GPS: {health.is_global_position_ok} (室内不需要)")
                        
                        # 获取初始航向
                        async for attitude in self.drone.telemetry.attitude_euler():
                            self.initial_yaw = attitude.yaw_deg
                            print(f"初始航向角: {self.initial_yaw:.1f}°")
                            return
                    break
            except Exception as e:
                print(f"获取健康状态出错: {e}")
            
            await asyncio.sleep(0.5)
        
        print("⚠ 本地定位超时，尝试继续...")
        try:
            async for attitude in self.drone.telemetry.attitude_euler():
                self.initial_yaw = attitude.yaw_deg
                print(f"初始航向角: {self.initial_yaw:.1f}°")
                break
        except:
            self.initial_yaw = 0.0
            print("使用默认航向角: 0.0°")
    
    async def takeoff(self, height=1.5):
        """起飞并进入 Offboard 模式"""
        print(f"起飞到 {height} 米...")
        
        # 1. 解锁
        print("解锁电机...")
        await self.drone.action.arm()
        await asyncio.sleep(2)
        
        # 2. 获取起飞点位置
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_north = position.position.north_m
            self.current_east = position.position.east_m
            self.current_height = 0.0
            break
        
        # 3. 设置起飞点悬停
        takeoff_position = PositionNedYaw(
            self.current_north,
            self.current_east,
            0.0,
            self.initial_yaw
        )
        
        # 4. 启动 Offboard 模式
        for i in range(5):
            await self.drone.offboard.set_position_ned(takeoff_position)
            await asyncio.sleep(0.1)
        
        try:
            await self.drone.offboard.start()
            print("Offboard 模式已启动")
        except OffboardError as e:
            print(f"Offboard 启动失败: {e}")
            return
        
        await asyncio.sleep(1)
        
        # 5. 上升到目标高度
        target_position = PositionNedYaw(
            self.current_north,
            self.current_east,
            -height,
            self.initial_yaw
        )
        
        # 持续发送直到达到高度
        while True:
            await self.drone.offboard.set_position_ned(target_position)
            await asyncio.sleep(0.1)
            
            async for pos in self.drone.telemetry.position_velocity_ned():
                current_height = -pos.position.down_m
                if current_height >= height - 0.1:
                    self.current_height = current_height
                    print(f"达到目标高度: {current_height:.2f} 米")
                    return
                break
    
    async def rotate_to_yaw(self, target_yaw, step=10):
        """旋转到指定航向角
        
        Args:
            target_yaw: 目标航向角（度），范围 -180 到 180
            step: 每次旋转的步长（度）
        """
        print(f"旋转到 {target_yaw}°...")
        
        # 获取当前航向
        current_yaw = await self.get_current_yaw()
        print(f"当前航向: {current_yaw:.1f}°")
        
        # 计算需要旋转的角度（最短路径）
        yaw_error = target_yaw - current_yaw
        
        # 规范化角度差到 -180 到 180
        if yaw_error > 180:
            yaw_error -= 360
        elif yaw_error < -180:
            yaw_error += 360
        
        print(f"需要旋转: {yaw_error:.1f}°")
        
        if abs(yaw_error) < 2:
            print("已在目标航向，无需旋转")
            return
        
        # 逐步旋转
        remaining = yaw_error
        
        while abs(remaining) > 2:
            # 计算这一步的旋转量
            rotation = step if remaining > 0 else -step
            if abs(rotation) > abs(remaining):
                rotation = remaining
            
            # 计算中间目标航向
            intermediate_yaw = current_yaw + rotation
            
            # 规范化角度
            if intermediate_yaw > 180:
                intermediate_yaw -= 360
            elif intermediate_yaw < -180:
                intermediate_yaw += 360
            
            # 发送旋转指令
            rotate_position = PositionNedYaw(
                self.current_north,
                self.current_east,
                -self.current_height,
                intermediate_yaw
            )
            
            # 持续发送直到达到中间目标
            for i in range(10):
                await self.drone.offboard.set_position_ned(rotate_position)
                await asyncio.sleep(0.1)
            
            # 等待旋转完成
            await asyncio.sleep(0.5)
            
            # 更新当前航向
            current_yaw = await self.get_current_yaw()
            remaining = target_yaw - current_yaw
            
            # 重新规范化
            if remaining > 180:
                remaining -= 360
            elif remaining < -180:
                remaining += 360
            
            print(f"当前航向: {current_yaw:.1f}°, 剩余: {remaining:.1f}°")
        
        print(f"✓ 旋转完成，当前航向: {await self.get_current_yaw():.1f}°")
    
    async def get_current_yaw(self):
        """获取当前航向角"""
        try:
            async for attitude in self.drone.telemetry.attitude_euler():
                return attitude.yaw_deg
        except Exception as e:
            print(f"获取航向失败: {e}")
            return 0.0
    
    async def hover(self, duration=3):
        """悬停指定时间"""
        print(f"悬停 {duration} 秒...")
        
        # 获取当前位置
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_north = position.position.north_m
            self.current_east = position.position.east_m
            self.current_height = -position.position.down_m
            break
        
        # 获取当前航向
        current_yaw = await self.get_current_yaw()
        
        hover_position = PositionNedYaw(
            self.current_north,
            self.current_east,
            -self.current_height,
            current_yaw
        )
        
        for i in range(duration * 10):
            await self.drone.offboard.set_position_ned(hover_position)
            await asyncio.sleep(0.1)
        
        print("悬停结束")
    
    async def move_forward(self, distance):
        """前进指定距离"""
        print(f"前进 {distance} 米...")
        
        # 获取当前位置和航向
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_north = position.position.north_m
            self.current_east = position.position.east_m
            break
        
        current_yaw = await self.get_current_yaw()
        
        # 计算目标位置（沿着当前航向方向）
        import math
        rad = math.radians(current_yaw)
        target_north = self.current_north + distance * math.cos(rad)
        target_east = self.current_east + distance * math.sin(rad)
        
        print(f"从 N={self.current_north:.2f}, E={self.current_east:.2f}")
        print(f"前进到 N={target_north:.2f}, E={target_east:.2f}")
        print(f"沿航向 {current_yaw:.1f}° 方向移动")
        
        target_position = PositionNedYaw(
            target_north,
            target_east,
            -self.current_height,
            current_yaw
        )
        
        # 持续发送直到到达
        while True:
            await self.drone.offboard.set_position_ned(target_position)
            await asyncio.sleep(0.1)
            
            async for pos in self.drone.telemetry.position_velocity_ned():
                current_north = pos.position.north_m
                current_east = pos.position.east_m
                
                # 计算距离目标点的距离
                distance_to_target = math.sqrt(
                    (current_north - target_north)**2 + 
                    (current_east - target_east)**2
                )
                
                if distance_to_target < 0.1:
                    print(f"✓ 到达位置: N={current_north:.2f}, E={current_east:.2f}")
                    return
                break
    
    async def land(self):
        """降落"""
        print("准备降落...")
        
        # 停止 Offboard 模式
        try:
            await self.drone.offboard.stop()
            print("已退出 Offboard 模式")
            await asyncio.sleep(1)
        except:
            pass
        
        # 执行降落
        await self.drone.action.land()
        print("降落指令已发送")
        
        # 等待触地
        while True:
            async for position in self.drone.telemetry.position_velocity_ned():
                if -position.position.down_m < 0.1:
                    print("✓ 无人机已触地")
                    return
            await asyncio.sleep(1)
    
    async def disarm(self):
        """锁桨"""
        await self.drone.action.disarm()
        print("✓ 锁桨完成")
    
    async def run_demo(self):
        """运行演示 - 包含偏航角调整"""
        print("=" * 60)
        print("NED 控制演示 - 起飞、旋转、前进、后退")
        print("=" * 60)
        
        try:
            # 1. 连接
            print("\n[步骤 1/7] 连接无人机...")
            await self.connect()
            
            # 2. 起飞
            print("\n[步骤 2/7] 起飞...")
            await self.takeoff(height=1.5)
            
            # 3. 悬停 2 秒
            print("\n[步骤 3/7] 起飞后悬停...")
            await self.hover(2)
            
            # ========== 新增：偏航角调整到 90 度 ==========
            print("\n[步骤 4/7] 调整偏航角到 90 度...")
            await self.rotate_to_yaw(target_yaw=0, step=15)
            
            # 4. 悬停 2 秒（观察旋转后的状态）
            print("\n[步骤 5/7] 旋转后悬停...")
            await self.hover(2)
            
            # 5. 前进 2 米（沿着新航向）
            print("\n[步骤 6/7] 前进 2 米...")
            await self.move_forward(3.0)
            
            # 6. 悬停 2 秒
            print("\n[步骤 7/7] 移动后悬停...")
            await self.hover(2)
            
            # 7. 降落
            print("\n[步骤 8/7] 降落...")
            await self.land()
            await self.disarm()
            
            print("\n" + "=" * 60)
            print("✓ 演示完成！")
            print("=" * 60)
            
        except Exception as e:
            print(f"错误: {e}")
            import traceback
            traceback.print_exc()
            await self.land()
            await self.disarm()


async def main():
    """主函数"""
    controller = SimpleNEDControl(port="/dev/cu.usbserial-110", baudrate=115200)
    await controller.run_demo()


if __name__ == "__main__":
    asyncio.run(main())