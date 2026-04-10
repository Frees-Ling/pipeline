#! /usr/bin/env python3
import asyncio
import math
import traceback
from datetime import datetime

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

SETPOINT_INTERVAL = 0.04
SETPOINT_WARMUP_SECONDS = 1.2
COMMAND_RETRY_DELAY = 0.6


class EmergencyStop(Exception):
    """Raised when the current maneuver is interrupted by an emergency stop."""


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
        except Exception as exc:
            self.log.error(f"{name} 执行失败: {exc}")
            self.log.debug(traceback.format_exc())
            raise


class MainControl(SafeControl):
    """Simple NED-based offboard control wrapper."""

    def __init__(self, port="/dev/..", baudrate=115200):
        super().__init__()
        self.drone = System()
        self.port = port
        self.baudrate = int(baudrate)

        self.initial_yaw = 0.0
        self.current_n = 0.0
        self.current_e = 0.0
        self.current_h = 0.0

        self.connected = False
        self.offboard_started = False
        self.stop_requested = False
        self.position_target = None
        self.setpoint_task = None
        self.local_position_ready = False
        self.armable = False

    def request_emergency_stop(self):
        self.stop_requested = True

    def clear_emergency_stop(self):
        self.stop_requested = False

    def _check_emergency_stop(self):
        if self.stop_requested:
            raise EmergencyStop("收到紧急停桨请求，当前动作已中断")

    async def _get_position(self):
        async for position in self.drone.telemetry.position_velocity_ned():
            return (
                position.position.north_m,
                position.position.east_m,
                position.position.down_m,
            )
        raise RuntimeError("无法获取无人机位置")

    async def _get_attitude(self):
        async for info in self.drone.telemetry.attitude_euler():
            return info
        raise RuntimeError("无法获取无人机姿态")

    async def _wait_for_connection(self):
        async for state in self.drone.core.connection_state():
            if state.is_connected:
                return state

    async def _read_health_once(self):
        async for health in self.drone.telemetry.health():
            self.local_position_ready = bool(health.is_local_position_ok)
            self.armable = bool(getattr(health, "is_armable", False))
            return health

    async def _wait_for_local_position(self):
        async for health in self.drone.telemetry.health():
            self.local_position_ready = bool(health.is_local_position_ok)
            self.armable = bool(getattr(health, "is_armable", False))
            if health.is_local_position_ok:
                return health

    async def _wait_for_armable(self):
        async for health in self.drone.telemetry.health():
            self.local_position_ready = bool(health.is_local_position_ok)
            self.armable = bool(getattr(health, "is_armable", False))
            if self.armable:
                return health

    async def get_yaw(self):
        try:
            info = await self._get_attitude()
            return info.yaw_deg
        except Exception as exc:
            self.log.error(f"获取航向角失败: {exc}")
            return 0.0

    async def _run_setpoint_loop(self):
        try:
            while self.position_target is not None:
                await self.drone.offboard.set_position_ned(self.position_target)
                await asyncio.sleep(SETPOINT_INTERVAL)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.log.warn(f"Setpoint 保活中断: {exc}")

    def _ensure_setpoint_task(self):
        if self.position_target is None:
            return
        if self.setpoint_task is None or self.setpoint_task.done():
            self.setpoint_task = asyncio.create_task(self._run_setpoint_loop())

    async def _stop_setpoint_task(self):
        self.position_target = None
        if self.setpoint_task is not None and not self.setpoint_task.done():
            self.setpoint_task.cancel()
            try:
                await self.setpoint_task
            except asyncio.CancelledError:
                pass
        self.setpoint_task = None

    async def limit_velocity(self):
        try:
            max_xy = await self.drone.param.get_param_float("MPC_XY_VEL_MAX")
            max_up = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_UP")
            max_down = await self.drone.param.get_param_float("MPC_Z_VEL_MAX_DN")

            self.log.info("========速度参数========")
            self.log.info(f"水平速度: {max_xy}")
            self.log.info(f"上升速度: {max_up}")
            self.log.info(f"下降速度: {max_down}")
        except Exception as exc:
            self.log.error("参数获取失败")
            self.log.debug(str(exc))

    async def connect(self):
        if self.connected:
            return

        connection_string = f"serial://{self.port}:{self.baudrate}"
        self.log.info(f"连接无人机: {connection_string}")
        await self.drone.connect(system_address=connection_string)

        try:
            await asyncio.wait_for(self._wait_for_connection(), timeout=25.0)
        except asyncio.TimeoutError as exc:
            raise TimeoutError("无人机连接超时") from exc

        self.connected = True
        self.log.success("无人机连接成功")

        try:
            health = await asyncio.wait_for(self._read_health_once(), timeout=5.0)
            if health.is_local_position_ok:
                self.log.success("本地定位OK")
            else:
                self.log.warn("本地定位暂未就绪，先保持链路连接")
            if getattr(health, "is_armable", False):
                self.log.success("飞控已满足解锁条件")
            else:
                self.log.warn("飞控暂未满足解锁条件")
        except Exception as exc:
            self.log.warn(f"健康状态读取失败: {exc}")

        try:
            attitude = await asyncio.wait_for(self._get_attitude(), timeout=5.0)
            self.initial_yaw = attitude.yaw_deg
            self.log.info(f"初始Yaw: {self.initial_yaw:.2f}")
        except Exception as exc:
            self.log.warn(f"初始姿态读取失败: {exc}")

    async def ensure_connected(self):
        if not self.connected:
            await self.connect()

    async def is_armed(self):
        async for armed in self.drone.telemetry.armed():
            return bool(armed)
        return False

    async def wait_until_armed(self, timeout=5.0):
        deadline = asyncio.get_running_loop().time() + timeout
        while asyncio.get_running_loop().time() < deadline:
            if await self.is_armed():
                return True
            await asyncio.sleep(0.2)
        return False

    async def wait_until_local_position(self, timeout=30.0):
        if self.local_position_ready:
            return

        self.log.info("等待本地定位就绪")
        try:
            await asyncio.wait_for(self._wait_for_local_position(), timeout=timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError("本地定位长期未就绪，无法进入位置控制") from exc

        self.log.success("本地定位恢复正常")

    async def wait_until_armable(self, timeout=20.0):
        if self.armable:
            return

        self.log.info("等待飞控满足解锁条件")
        try:
            await asyncio.wait_for(self._wait_for_armable(), timeout=timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError("飞控长期未满足解锁条件，请检查预检、安全开关与定位状态") from exc

        self.log.success("飞控满足解锁条件")

    async def _capture_origin(self):
        north, east, down = await self._get_position()
        yaw = await self.get_yaw()
        self.current_n = north
        self.current_e = east
        self.current_h = max(0.0, -down)
        self.initial_yaw = yaw
        return north, east, down, yaw

    async def _prepare_hold_target(self, refresh_origin=True):
        await self.wait_until_local_position()

        if refresh_origin or self.position_target is None:
            north, east, down, yaw = await self._capture_origin()
        else:
            north = self.current_n
            east = self.current_e
            down = -self.current_h
            yaw = self.initial_yaw

        hold_position = PositionNedYaw(north, east, down, yaw)
        self.position_target = hold_position
        self._ensure_setpoint_task()
        return hold_position

    async def _warmup_setpoints(self, duration=SETPOINT_WARMUP_SECONDS):
        if self.position_target is None:
            await self._prepare_hold_target(refresh_origin=True)
        deadline = asyncio.get_running_loop().time() + max(SETPOINT_INTERVAL, duration)
        while asyncio.get_running_loop().time() < deadline:
            self._check_emergency_stop()
            await asyncio.sleep(SETPOINT_INTERVAL)

    async def _start_offboard(self, retries=2):
        if self.offboard_started:
            return

        last_exc = None
        for attempt in range(1, retries + 1):
            self._check_emergency_stop()
            await self._warmup_setpoints()
            try:
                await self.drone.offboard.start()
                self.offboard_started = True
                self.log.success("Offboard 启动成功")
                return
            except OffboardError as exc:
                last_exc = exc
                self.log.warn(f"Offboard 启动失败，第 {attempt}/{retries} 次: {exc}")
                await asyncio.sleep(COMMAND_RETRY_DELAY)

        self.log.error(f"Offboard 启动失败: {last_exc}")
        raise last_exc

    async def prepare_control_session(self, refresh_origin=True):
        await self.ensure_connected()
        await self._prepare_hold_target(refresh_origin=refresh_origin)
        await self._warmup_setpoints()

    async def ensure_position_control(self):
        await self.prepare_control_session(refresh_origin=True)
        if self.offboard_started:
            return
        await self._start_offboard()

    async def prepare_takeoff_session(self):
        await self.ensure_connected()
        await self.prepare_control_session(refresh_origin=True)

        prearm_start_failed = None
        if not self.offboard_started:
            try:
                await self._start_offboard(retries=1)
            except Exception as exc:
                prearm_start_failed = exc
                self.log.warn(f"预解锁 Offboard 启动失败，回退到先解锁再进入 Offboard: {exc}")

        if not await self.is_armed():
            await self.arm()

        if not self.offboard_started:
            await self._start_offboard(retries=2)

        if prearm_start_failed is None:
            self.log.info("起飞控制会话已按 setpoint 预热 -> Offboard -> 解锁 顺序建立")
        else:
            self.log.info("起飞控制会话已建立，当前飞控使用先解锁再进入 Offboard 的兼容路径")

    async def arm(self, retries=3):
        await self.ensure_connected()
        self.clear_emergency_stop()
        if await self.is_armed():
            self.log.info("无人机已经处于解锁状态")
            return

        await self.wait_until_armable()
        last_exc = None
        for attempt in range(1, retries + 1):
            self._check_emergency_stop()
            try:
                self.log.info(f"解锁电机，第 {attempt}/{retries} 次")
                await self.drone.action.arm()
                if await self.wait_until_armed(timeout=3.0):
                    self.log.success("解锁成功")
                    return
                raise TimeoutError("arm 指令已发送，但飞控未在 3 秒内确认解锁")
            except Exception as exc:
                last_exc = exc
                if await self.is_armed():
                    self.log.success("解锁成功")
                    return
                if attempt < retries:
                    self.log.warn(f"解锁失败，准备重试: {exc}")
                    await asyncio.sleep(COMMAND_RETRY_DELAY)

        raise last_exc

    async def takeoff(self, height=1.0, timeout=25.0):
        # await self.prepare_takeoff_session()
        await self.arm()
        await self.ensure_position_control()
        self.clear_emergency_stop()

        height = max(0.3, float(height))
        north, east, _, yaw = await self._capture_origin()

        target = PositionNedYaw(north, east, -height, yaw)
        self.position_target = target
        self._ensure_setpoint_task()
        deadline = asyncio.get_running_loop().time() + timeout
        self.log.info(f"起飞目标: {height:.2f}m")

        while asyncio.get_running_loop().time() < deadline:
            self._check_emergency_stop()
            await asyncio.sleep(0.1)

            north, east, down = await self._get_position()
            altitude = max(0.0, -down)
            self.current_n = north
            self.current_e = east
            self.current_h = altitude

            if altitude >= height - 0.05:
                self.log.success(f"到达高度: {altitude:.2f}m")
                return altitude

        raise TimeoutError(f"起飞超时，未在 {timeout:.0f}s 内到达 {height:.2f}m")

    async def forward(self, distance, timeout=20.0):
        await self.arm()
        await self.ensure_position_control()
        self._check_emergency_stop()

        distance = float(distance)
        north, east, down = await self._get_position()
        yaw = await self.get_yaw()

        self.current_n = north
        self.current_e = east
        self.current_h = max(0.0, -down)

        rad = math.radians(yaw)
        target_n = north + distance * math.cos(rad)
        target_e = east + distance * math.sin(rad)
        target = PositionNedYaw(target_n, target_e, down, yaw)
        self.position_target = target
        self._ensure_setpoint_task()
        deadline = asyncio.get_running_loop().time() + timeout

        self.log.info(f"前进 {distance:.2f}m")
        while asyncio.get_running_loop().time() < deadline:
            self._check_emergency_stop()
            await asyncio.sleep(0.1)

            north, east, down = await self._get_position()
            self.current_n = north
            self.current_e = east
            self.current_h = max(0.0, -down)

            remain = math.hypot(north - target_n, east - target_e)
            if remain < 0.12:
                self.log.success("前进完成")
                return

        raise TimeoutError(f"前进超时，未在 {timeout:.0f}s 内完成 {distance:.2f}m")

    async def forword(self, distance):
        await self.forward(distance)

    async def turn_to_yaw(self, target_yaw, step=10):
        await self.arm()
        await self.ensure_position_control()
        current_yaw = await self.get_yaw()
        self.log.info(f"当前航向: {current_yaw:.2f}")

        remaining = target_yaw - current_yaw
        if remaining > 180:
            remaining -= 360
        elif remaining < -180:
            remaining += 360

        if abs(remaining) <= 2:
            self.log.info("已经接近目标航向，无需旋转")
            return

        while abs(remaining) >= 2:
            self._check_emergency_stop()
            rotation = step if remaining > 0 else -step
            if abs(rotation) > abs(remaining):
                rotation = remaining

            current_yaw += rotation
            if current_yaw > 180:
                current_yaw -= 360
            elif current_yaw < -180:
                current_yaw += 360

            rotate_position = PositionNedYaw(
                self.current_n,
                self.current_e,
                -self.current_h,
                current_yaw,
            )

            self.position_target = rotate_position
            self._ensure_setpoint_task()
            await asyncio.sleep(1.0)

            remaining = target_yaw - current_yaw
            if remaining > 180:
                remaining -= 360
            elif remaining < -180:
                remaining += 360

            self.log.info(f"当前航向: {current_yaw:.2f}, 剩余: {remaining:.2f}")

        self.log.success(f"旋转完成，当前航向: {await self.get_yaw():.2f}")

    async def land(self, timeout=35.0):
        await self.ensure_connected()
        self.log.info("开始降落")

        try:
            await self._stop_setpoint_task()
            await self.drone.offboard.stop()
            self.log.info("退出 Offboard")
        except Exception as exc:
            self.log.warn(f"Offboard 退出异常: {exc}")
        finally:
            self.offboard_started = False

        await self.drone.action.land()

        deadline = asyncio.get_running_loop().time() + timeout
        while asyncio.get_running_loop().time() < deadline:
            self._check_emergency_stop()
            _, _, down = await self._get_position()
            altitude = max(0.0, -down)
            self.current_h = altitude
            if altitude < 0.1:
                self.current_h = 0.0
                self.log.success("已降落")
                return
            await asyncio.sleep(0.5)

        raise TimeoutError(f"降落超时，未在 {timeout:.0f}s 内检测到落地")

    async def hover(self, seconds=1):
        await self.arm()
        await self.ensure_position_control()
        seconds = max(0.5, float(seconds))

        north, east, down = await self._get_position()
        yaw = await self.get_yaw()
        self.current_n = north
        self.current_e = east
        self.current_h = max(0.0, -down)

        hold_position = PositionNedYaw(north, east, down, yaw)
        self.log.info(f"悬停 {seconds:.1f} 秒")
        self.position_target = hold_position
        self._ensure_setpoint_task()

        deadline = asyncio.get_running_loop().time() + seconds
        while asyncio.get_running_loop().time() < deadline:
            self._check_emergency_stop()
            await asyncio.sleep(0.1)

        self.log.success("悬停结束")

    async def disarm(self):
        await self.ensure_connected()
        self.log.info("上锁电机")
        await self.drone.action.disarm()

    async def emergency_stop(self):
        await self.ensure_connected()
        self.request_emergency_stop()
        self.log.warn("触发紧急停桨")

        try:
            await self._stop_setpoint_task()
            if self.offboard_started:
                await self.drone.offboard.stop()
        except Exception as exc:
            self.log.warn(f"紧急停桨前退出 Offboard 失败: {exc}")
        finally:
            self.offboard_started = False

        kill = getattr(self.drone.action, "kill", None)
        terminate = getattr(self.drone.action, "terminate", None)

        if callable(kill):
            try:
                await kill()
                self.log.success("已执行 kill 停桨")
                return
            except Exception as exc:
                self.log.warn(f"kill 停桨失败，准备回退: {exc}")

        if callable(terminate):
            try:
                await terminate()
                self.log.success("已执行 terminate 停桨")
                return
            except Exception as exc:
                self.log.warn(f"terminate 停桨失败，准备回退: {exc}")

        await self.drone.action.disarm()
        self.log.warn("当前固件不支持 kill，已回退为 disarm")
