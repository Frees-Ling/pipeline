#! /usr/bin/env python3
import math
import asyncio
import traceback
from datetime import datetime

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

class Logger:
    def __init__(self, name="MAIN"):
        self.name = name

    def _log(self, level, msg):
        time_str = datetime.now().strftime("%H:%M:%S")
        print(f"[{time_str}] [{self.name}] [{level}] {msg}")

    def info(self, msg):
        self._log("INFO", msg)

    def success(self, msg):
        self._log("SUCCESS", msg)

    def warn(self, msg):
        self._log("WARN", msg)

    def error(self, msg):
        self._log("ERROR", msg)

    def debug(self, msg):
        self._log("DEBUG", msg)

class SafeControl:
    def __init__(self):
        self.log = Logger(self.__class__.__name__)

    async def safe_run(self, coro, name="TASK"):
        try:
            return await coro
        except Exception as e:
            self.log.error(f"{name} 执行失败: {e}")
            self.log.debug(traceback.format_exc())
            raise

class MainControl(SafeControl):
    """Based on NED control"""

    def __init__(self, port="/dev/..", baudrate=115200):
        super().__init__()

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
            self.log.error(f"获取航向角失败: {e}")
            return 0.0

    async def limit_velocity(self):
        try:
            R_MAX_XY = await self.drone.param.get_param_float("MPC_XY_VEL_MAX")
            R_MAX_UP = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_UP")
            R_MAX_DN = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_DN")

            self.log.info("========速度参数========")
            self.log.info(f"水平速度: {R_MAX_XY}")
            self.log.info(f"上升速度: {R_MAX_UP}")
            self.log.info(f"下降速度: {R_MAX_DN}")

        except Exception as e:
            self.log.error("参数获取失败")
            self.log.debug(str(e))
            
    async def turn_to_yaw(self, target_yaw, step=10):
        current_yaw = await self.get_yaw()
        self.log.info(f"当前航向：{current_yaw}")

        delta_yaw = target_yaw - current_yaw

        if delta_yaw > 180:
            delta_yaw -= 360
        elif delta_yaw < -180:
            delta_yaw += 360

        if delta_yaw < 0:
            self.log.info(f"要到达目标航向，需要逆时针旋转 {-delta_yaw:.2f}°")
        else:
            self.log.info(f"要到达目标航向，需要顺时针旋转 {delta_yaw:.2f}°")
            
        if abs(delta_yaw) <= 2:
            self.log.info("已经在大致目标航向，无需旋转")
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
                
            self.log.info(f"当前航向： {current_yaw:.2f}, 剩余： {remaining:.2f}")
            
        self.log.success(f"旋转完成，当前航向： {await self.get_yaw():.2f}")

    async def connect(self):
        connection_string = f"serial://{self.port}:{self.baudrate}"
        self.log.info(f"连接无人机: {connection_string}")

        await self.drone.connect(system_address=connection_string)

        connected = False

        for i in range(50):
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    self.log.success("无人机连接成功")
                    connected = True
                    break
            if connected:
                break
            self.log.warn(f"连接失败，重试 {i+1}/50")
            await asyncio.sleep(0.5)

        if not connected:
            raise Exception("连接超时")

        self.log.info("开始系统检查")

        start_time = asyncio.get_event_loop().time()

        while asyncio.get_event_loop().time() - start_time < 30:
            try:
                async for health in self.drone.telemetry.health():
                    if health.is_local_position_ok:
                        self.log.success("本地定位OK")

                        async for attitude in self.drone.telemetry.attitude_euler():
                            self.initial_yaw = attitude.yaw_deg
                            self.log.info(f"初始Yaw: {self.initial_yaw}")
                            return
                    break
            except Exception as e:
                self.log.warn(f"健康状态读取失败: {e}")

            await asyncio.sleep(0.5)

        raise Exception("定位超时")

    async def takeoff(self, height=1.0):
        self.log.info(f"起飞目标: {height}m")

        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_n = position.position.north_m
            self.current_e = position.position.east_m
            self.current_h = position.position.down_m
            break

        self.log.debug(f"起飞点: N={self.current_n}, E={self.current_e}")

        origin = PositionNedYaw(
            self.current_n,
            self.current_e,
            self.current_h,
            self.initial_yaw
        )

        for _ in range(5):
            await self.drone.offboard.set_position_ned(origin)
            await asyncio.sleep(0.1)

        try:
            await self.drone.offboard.start()
            self.log.success("Offboard启动成功")
        except OffboardError as e:
            self.log.error(f"Offboard失败: {e}")
            return

        target = PositionNedYaw(
            self.current_n,
            self.current_e,
            -height,
            self.initial_yaw
        )

        while True:
            await self.drone.offboard.set_position_ned(target)
            await asyncio.sleep(0.1)

            async for pos in self.drone.telemetry.position_velocity_ned():
                h = -pos.position.down_m
                self.log.info(f"当前高度: {h:.2f}m, 目标高度: {height:.2f}m")
                if h >= height - 0.05:
                    self.current_h = h
                    self.log.success(f"到达高度: {h:.2f}m")
                    return
                break

    async def forword(self, distance):
        self.log.info(f"前进 {distance}m")

        async for pos in self.drone.telemetry.position_velocity_ned():
            self.current_n = pos.position.north_m
            self.current_e = pos.position.east_m
            break

        yaw = await self.get_yaw()

        rad = math.radians(yaw)
        target_n = self.current_n + distance * math.cos(rad)
        target_e = self.current_e + distance * math.sin(rad)

        target = PositionNedYaw(
            target_n,
            target_e,
            -self.current_h,
            yaw
        )

        while True:
            await self.drone.offboard.set_position_ned(target)
            await asyncio.sleep(0.1)

            async for pos in self.drone.telemetry.position_velocity_ned():
                dn = pos.position.north_m
                de = pos.position.east_m

                remain = math.sqrt((dn - target_n)**2 + (de - target_e)**2)
                self.log.info(f"已经前进距离：{distance - remain:.2f}m, 剩余距离: {remain:.2f}m")
                if remain < 0.1:
                    self.log.success(f"前进完成")
                    return
                break

    async def land(self):
        self.log.info("开始降落")

        # try:
        #     await self.drone.offboard.stop()
        #     self.log.info("退出Offboard")
        # except Exception as e:
        #     self.log.warn(f"Offboard退出异常: {e}")

        await self.drone.action.land()

        while True:
            async for pos in self.drone.telemetry.position_velocity_ned():
                self.log.info(f"当前高度: {-pos.position.down_m:.2f}m")
                if -pos.position.down_m < 0.1:
                    self.log.success("已降落")
                    return
            await asyncio.sleep(1)
            
    async def hover(self, second=1):
        self.log.info(f"悬停 {second * 5} 秒")
        
        async for position in self.drone.telemetry.position_velocity_ned():
            self.current_n = position.position.north_m
            self.current_e = position.position.east_m
            self.current_h = -position.position.down_m
            break
        
        current_yaw = await self.get_yaw()
        
        hover_position = PositionNedYaw(
            self.current_n,
            self.current_e,
            -self.current_h,
            current_yaw
        )
        
        for i in range(second * 10):
            self.log.info(f"悬停 { i * 0.5:.1f} 秒")
            await self.drone.offboard.set_position_ned(hover_position)
            await asyncio.sleep(0.5)
            
        self.log.info("悬停结束")

    async def arm(self):
        self.log.info("解锁电机")
        await self.drone.action.arm()

    async def disarm(self):
        self.log.info("上锁电机")
        await asyncio.sleep(2.0)
        await self.drone.action.disarm()
        

async def main():
    control = MainControl(port="/dev/ttyS0", baudrate="115200")
    
    current_yaw = control.get_yaw()

    try:
        await control.safe_run(control.connect(), "连接")
        await control.safe_run(control.limit_velocity(), "参数读取")
        await control.safe_run(control.arm(), "解锁")
        await control.safe_run(control.takeoff(1.2), "起飞")
        await control.safe_run(control.hover(second=1),"悬停")
        await control.safe_run(control.forword(6.4), "前进")
        await control.safe_run(control.hover(second=1),"悬停")
        await control.safe_run(control.turn_to_yaw(target_yew=current_yaw+180))
        await control.safe_run(control.hover(second=1),"悬停")
        await control.safe_run(control.forword(6.4), "前进")
        await control.safe_run(control.hover(second=1),"悬停")
        await control.safe_run(control.land(), "降落")
        await control.safe_run(control.disarm(), "上锁")

    except Exception as e:
        control.log.error(f"任务失败: {e}")


if __name__ == "__main__":
    asyncio.run(main())