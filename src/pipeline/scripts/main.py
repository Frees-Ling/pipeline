#! /usr/bin/env python3
import math
import asyncio

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

class MainControl:
    """Based on NED control
    """
    def __init__(self, port="/dev/..", baudrate=115200):
        self.drone = System()
        self.port = port
        self.baudrate = baudrate
        self.initial_yaw = 0.0
        self.current_n = 0.0
        self.current_e = 0.0
        self.current_h = 0.0
        self.environment = "room"
        
    async def get_yaw(self):
        try:
            async for info in self.drone.telemetry.attitude_euler():
                return info.yaw_deg
        except Exception as e:
            print(f"获取航向角失败：{e}")
            return 0.0
    
    async def limit_velocity(self, MAX_XY=0.4, MAX_UP=0.5, MAX_DN=0.3):
        try:
            R_MAX_XY = await self.drone.param.get_param_float("MPC_XY_VEL_MAX")
            R_MAX_UP = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_UP")
            R_MAX_DN = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_DN")
            
            print("========调试信息=========")
            print(f"最大水平速度： {R_MAX_XY}")
            print(f"最大上升速度： {R_MAX_UP}")
            print(f"最大下降速度： {R_MAX_DN}")
            
            if R_MAX_XY != MAX_XY:
                self.drone.param.set_param_float("MPC_XY_VEL_MAX", MAX_XY)
                R_MAX_XY = await self.drone.param.get_param_float("MPC_XY_VEL_MAX")
                if R_MAX_XY == MAX_XY:
                    print("参数修改成功！")
                else:
                    raise Exception("参数修改失败！")
                    
            if R_MAX_UP != MAX_UP:
                self.drone.param.set_param_float("MPC_Z_VEL_MAX_UP", MAX_UP)
                R_MAX_UP = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_UP")
                if R_MAX_UP == MAX_UP:
                    print("参数修改成功！")
                else:
                    raise Exception("参数修改失败！")
                    
            if R_MAX_DN != MAX_DN:
                self.drone.param.set_param_float("MPC_Z_VEL_MAX_DN", MAX_DN)
                R_MAX_DN = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_DN")
                if R_MAX_DN == MAX_DN:
                    print("参数修改成功！")
                else:
                    raise Exception("参数修改失败！")
                    
        except Exception as e:
            print(f"参数修改失败")
            print(f"错误类型： {type(e).__name__}")
            print(f"错误信息： {e}")
    
    async def connect(self):
        """Connect UAV
        """
        connection_string = f"serial://{self.port}:{self.baudrate}"
        print(f"正在连接无人机端口{connection_string}")
        
        await self.drone.connect(system_address=connection_string)
        
        connected = False
        count = 0
        for _ in range(50):
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    print("无人机连接成功！")
                    connected = True
                    break
            if connected:
                count += 1
                print(f"无人机第{count}次连接失败,正在重试")
                break
            await asyncio.sleep(0.5)
        if not connected:
            print("无人机连接超时！")
            raise Exception("连接超时！请检查无人机端口是否正确！")
        
        print("等待系统检查（室内模式）")
        
        start_time = asyncio.get_event_loop().time()
        print(f"系统开始检查------时间戳：{start_time}")
        
        timeout_flag = False
        timeout = 30
        
        while asyncio.get_event_loop().time() - start_time < timeout:
            try:
                async for health in self.drone.telemetry.health():
                    if health.is_local_position_ok:
                        print("【已检测到本地位置】")
                        print(f"陀螺仪校准：  {health.is_gyrometer_calibration_ok}")
                        print(f"加速度计校准：{health.is_accelerometer_calibration_ok}")
                        print(f"磁力计校准：  {health.is_magnetometer_calibration_ok}")
                        if self.environment == "outside":
                            print(f"GPS校准： {health.is_global_position_ok}")
                        
                        async for attitude in self.drone.telemetry.attitude_euler():
                            self.initial_yaw = attitude.yaw_deg
                            print(f"定位到初始航向： {self.initial_yaw}")
                            timeout_flag = True
                            return
                    break
            except Exception as e:
                print(f"获取健康状态出错： {e}")
                
            await asyncio.sleep(0.5)
        
        if not timeout_flag:
            raise Exception("本地定位超时！请重试")
    
    async def takeoff(self, height=1.0):
        print(f"计划起飞高度：{height}米")
        print("正在执行计划")
        
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_n = position.position.north_m
            self.current_e = position.position.east_m
            self.current_h = position.position.down_m #负值
            break
        
        print(f"起飞点位置：North:{self.current_n}, East:{self.current_e}, Height:{self.current_h}")
        
        origin_position = PositionNedYaw(
            self.current_n,
            self.current_e,
            self.current_h,
            self.initial_yaw
        )
        
        for _ in range(5):
            await self.drone.offboard.set_position_ned(origin_position)
            await asyncio.sleep(0.1)
            
        try:
            await self.drone.offboard.start()
            print("已启动Offboard！")
        except OffboardError as e:
            print(f"Offboard 启动失败： {e}")
            return
        
        await asyncio.sleep(1)
        
        target_position = PositionNedYaw(
            self.current_n,
            self.current_e,
            -height,
            self.initial_yaw
        )
        
        while True:
            await self.drone.offboard.set_position_ned(target_position)
            await asyncio.sleep(0.1)
            
            async for position in self.drone.telemetry.position_velocity_ned():
                current_height = -position.position.down_m
                if current_height >= height - 0.05:
                    self.current_h = current_height
                    print(f"已经到达目标高度： {self.current_h:.2f}米")
                    return
                break
    
    async def forword(self, distance):
        print(f"前进: {distance}")
        
        x = self.current_h
        
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_n = position.position.north_m
            self.current_e = position.position.east_m
            self.current_h = position.position.down_m
            break
        
        current_yaw = self.get_yaw()
        
        print(f"当前位置： \
              North:{self.current_n}, \
              East: {self.current_e}, \
              Height: {self.current_h}, \
              Yaw: {current_yaw}")
        
        rad = math.radians(current_yaw)
        target_north = self.current_n + distance * math.cos(rad)
        target_east = self.current_e + distance * math.sin(rad)
        
        target_position = PositionNedYaw(
            self.current_n,
            self.current_e,
            -x,
            current_yaw
        )
        
        while True:
            await self.drone.offboard.set_position_ned(target_position)
            await asyncio.sleep(0.1)
            
            async for pos in self.drone.telemetry.position_velocity_ned():
                self.current_n = pos.position.north_m
                self.current_e = pos.position.east_m
                
                remaining = math.sqrt(
                    (self.current_n - target_north) ** 2 + (self.current_e - target_east) ** 2
                )
                
                if remaining < 0.1:
                    print(f"已前进 {distance}")
                    return
                break
        
    
    async def land(self):
        print("准备降落")
        
        try:
            await self.drone.offboard.stop()
            print("已经推出Offboard模式")
            await asyncio.sleep(1)
        except Exception as e:
            print(f"ERROR: {e}")
            
        await self.drone.action.land()
        print("已发送降落指令")
        
        while True:
            async for pos in self.drone.telemetry.position_velocity_ned():
                if -pos.position.down_m < 0.1:
                    print("无人机已经降落")
                    return
            await asyncio.sleep(1)
    
    async def turn_to_yaw(self, target_yaw, step=10):
        current_yaw = await self.get_yaw()
        print(f"当前航向：{current_yaw}")

        delta_yaw = target_yaw - current_yaw

        if delta_yaw > 180:
            delta_yaw -= 360
        elif delta_yaw < -180:
            delta_yaw += 360

        if delta_yaw < 0:
            print(f"要到达目标航向，需要逆时针旋转 {-delta_yaw:.2f}°")
        else:
            print(f"要到达目标航向，需要顺时针旋转 {delta_yaw:.2f}°")
            
        if abs(delta_yaw) <= 2:
            print("已经在大致目标航向，无需旋转")
            return
        
        remaining = delta_yaw
        
        while abs(remaining) >= 2:
            rotation = step if remaining > 0 else -step
            if abs(rotation) > abs(remaining):
                rotation = remaining
                
            intermediate_yaw = current_yaw + rotation
            
            if intermediate_yaw > 180:
                intermediate_yaw -= 360
            elif intermediate_yaw < 180:
                intermediate_yaw += 360
                
            rotate_position = PositionNedYaw(
                self.current_n,
                self.current_e,
                -self.current_h,
                intermediate_yaw
            )
            
            for _ in range(10):
                await self.drone.offboard.set_position_ned(rotate_position)
                await asyncio.sleep(0.1)
                
            await asyncio.sleep(2.0)
            
            current_yaw = await self.get_yaw()
            remaining = target_yaw - current_yaw
            
            if remaining > 180:
                remaining -= 360
            elif remaining < -180:
                remaining += 360
                
            print(f"当前航向： {current_yaw:.2f}, 剩余： {remaining:.2f}")
            
        print(f"旋转完成，当前航向： {await self.get_yaw():.2f}")
            
    async def hover(self, second=1.0):
        print(f"悬停 {second} 秒")
        
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_n = position.position.north_m
            self.current_e = position.position.east_m
            self.current_h = position.position.down_m
            break
        
        current_yaw = self.get_yaw()
        
        hover_position = PositionNedYaw(
            self.current_n,
            self.current_e,
            -self.current_h,
            current_yaw
        )
        
        for _ in range(second * 10):
            await self.drone.offboard.set_position_ned(hover_position)
            await asyncio.sleep(0.5)
            
        print("悬停结束")
    
    async def arm(self):
        print("\n正在解锁电机")
        await self.drone.action.arm()
        await asyncio.sleep(2)
    
    async def disarm(self):
        print("\n正在上锁电机")
        await self.drone.action.disarm()
        await asyncio.sleep(2)
    
async def main():
    control = MainControl(port="/dev/cu.usbserial-110", baudrate="115200")
    
    print("=" * 60)
    print(" START TEST ")
    print("=" * 60)
    
    try:
        print("\n 连接无人机")
        await control.connect()
        
        print("\n 检查模式")
        await control.limit_velocity()
        
        print("\n 解锁")
        await control.arm()
        
        print("\n 起飞")
        await control.takeoff(height=1.0)
        
        print("\n 悬停")
        await control.hover(second=5.0)
        
        print("\n 前进")
        await control.forword(distance=2.0)
        
        print("\n 悬停")
        await control.hover(second=5.0)
        
        print("\n 降落")
        await control.land()
        
        print("\n 上锁电机")
        await control.disarm()
        
        print("=" * 60)
        print("TEST OVERRRRRRRRRRRRRRRRRRRRRRRRRRRRR!")
        print("=" * 60)
        
    except Exception as e:
        print(f"ERROR: {e}")
        
if __name__ == "__main__":
    asyncio.run(main())