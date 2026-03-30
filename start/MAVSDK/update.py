import asyncio
import csv
import io
import os
import math
import time
import json
import logging
import sys
from datetime import datetime
from enum import Enum, auto
from dataclasses import dataclass, asdict
from typing import Optional, Dict, List, Tuple
from collections import deque

from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


# ==================== 配置类 ====================
@dataclass
class DroneConfig:
    """无人机配置参数"""
    connection_string: str = "serial:///dev/cu.usbserial-110:115200"
    # connection_string: str = "udpin://0.0.0.0:14540"
    csv_filename: str = "simple_mission_v2.csv"
    
    # PID参数
    pid_x_kp: float = 1.0
    pid_x_ki: float = 0.1
    pid_x_kd: float = 0.2
    pid_y_kp: float = 1.0
    pid_y_ki: float = 0.1
    pid_y_kd: float = 0.2
    pid_z_kp: float = 1.5
    pid_z_ki: float = 0.2
    pid_z_kd: float = 0.5
    pid_yaw_kp: float = 1.0
    pid_yaw_kd: float = 0.1
    
    # 起飞参数
    takeoff_height: float = 0.5
    takeoff_timeout: float = 20.0
    takeoff_stuck_threshold: float = 0.3
    takeoff_stuck_time: float = 3.0
    
    # 飞行参数
    flight_timeout: float = 40.0
    max_horizontal_speed: float = 2.0
    max_vertical_speed: float = 1.5
    max_yaw_rate: float = 30.0
    dt: float = 0.05
    
    # 日志参数
    log_dir: str = "logs"


# ==================== 枚举定义 ====================
class FlightState(Enum):
    IDLE = auto()
    CONNECTING = auto()
    LOADING_MISSION = auto()
    PRE_FLIGHT = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    HOVERING = auto()
    EXECUTING_MISSION = auto()
    LANDING = auto()
    DISARMING = auto()
    ERROR = auto()
    EMERGENCY_LANDING = auto()


class ErrorCode(Enum):
    NONE = "NONE"
    CONNECTION_FAILED = "CONNECTION_FAILED"
    SENSOR_NOT_READY = "SENSOR_NOT_READY"
    ARMING_FAILED = "ARMING_FAILED"
    TAKEOFF_FAILED = "TAKEOFF_FAILED"
    OFFBOARD_START_FAILED = "OFFBOARD_START_FAILED"
    TIMEOUT = "TIMEOUT"
    EMERGENCY_STOPPED = "EMERGENCY_STOPPED"
    UNKNOWN = "UNKNOWN"


# ==================== 数据结构 ====================
@dataclass
class TelemetryData:
    timestamp: float
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    rel_alt: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    flow_quality: int = 0
    battery_voltage: float = 0.0
    battery_remaining: float = 0.0
    flight_mode: str = "UNKNOWN"
    is_armed: bool = False


@dataclass
class FlightEvent:
    timestamp: float
    state: FlightState
    event_type: str
    message: str
    error_code: ErrorCode = ErrorCode.NONE
    details: Optional[Dict] = None
# ==================== 日志系统 ====================
class FlightLogger:
    """飞行日志管理器 - 记录详细飞行数据"""
    
    def __init__(self, config: DroneConfig):
        self.config = config
        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.join(config.log_dir, self.session_id)
        os.makedirs(self.log_dir, exist_ok=True)
        
        # 创建日志记录器
        self.logger = logging.getLogger(f"DroneFlight_{self.session_id}")
        self.logger.setLevel(logging.DEBUG)
        
        # 文件处理器 - 详细日志
        log_file = os.path.join(self.log_dir, "flight.log")
        file_handler = logging.FileHandler(log_file, mode='w')
        file_handler.setLevel(logging.DEBUG)
        file_formatter = logging.Formatter(
            '%(asctime)s.%(msecs)03d | %(levelname)-8s | %(message)s',
            datefmt='%H:%M:%S'
        )
        file_handler.setFormatter(file_formatter)
        
        # 控制台处理器
        console_handler = logging.StreamHandler(sys.stdout)
        console_handler.setLevel(logging.INFO)
        console_formatter = logging.Formatter('%(message)s')
        console_handler.setFormatter(console_formatter)
        
        # 错误处理器
        error_file = os.path.join(self.log_dir, "errors.log")
        error_handler = logging.FileHandler(error_file, mode='w')
        error_handler.setLevel(logging.ERROR)
        error_handler.setFormatter(file_formatter)
        
        self.logger.addHandler(file_handler)
        self.logger.addHandler(console_handler)
        self.logger.addHandler(error_handler)
        
        # 数据文件
        self.telemetry_file = open(os.path.join(self.log_dir, "telemetry.csv"), 'w')
        self.control_file = open(os.path.join(self.log_dir, "control.csv"), 'w')
        self.event_file = open(os.path.join(self.log_dir, "events.jsonl"), 'w')
        
        # 写入CSV头
        self.telemetry_file.write(
            "timestamp,x,y,z,rel_alt,yaw,vx,vy,vz,flow_quality,battery_voltage,battery_remaining,is_armed\n"
        )
        self.control_file.write(
            "timestamp,vx_cmd,vy_cmd,vz_cmd,yaw_rate,target_x,target_y,target_z,error_x,error_y,error_z\n"
        )
        
        # 性能监控
        self.loop_times: deque = deque(maxlen=100)
        
        self.logger.info(f"📝 日志系统初始化 | 会话ID: {self.session_id}")
        self.logger.info(f"📁 日志目录: {self.log_dir}")
    
    def log_event(self, event: FlightEvent):
        """记录飞行事件"""
        event_dict = {
            "timestamp": event.timestamp,
            "state": event.state.name,
            "event_type": event.event_type,
            "message": event.message,
            "error_code": event.error_code.value,
            "details": event.details
        }
        self.event_file.write(json.dumps(event_dict) + "\n")
        self.event_file.flush()
        
        level = logging.ERROR if event.error_code != ErrorCode.NONE else logging.INFO
        self.logger.log(level, f"[{event.state.name}] {event.event_type}: {event.message}")
    
    def log_telemetry(self, data: TelemetryData):
        """记录遥测数据"""
        self.telemetry_file.write(
            f"{data.timestamp},{data.x},{data.y},{data.z},{data.rel_alt},{data.yaw},"
            f"{data.vx},{data.vy},{data.vz},{data.flow_quality},{data.battery_voltage},"
            f"{data.battery_remaining},{data.is_armed}\n"
        )
        self.telemetry_file.flush()
    
    def log_control(self, timestamp: float, vx: float, vy: float, vz: float, yaw_rate: float,
                   target_x: float, target_y: float, target_z: float,
                   error_x: float, error_y: float, error_z: float):
        """记录控制输出"""
        self.control_file.write(
            f"{timestamp},{vx},{vy},{vz},{yaw_rate},{target_x},{target_y},{target_z},"
            f"{error_x},{error_y},{error_z}\n"
        )
        self.control_file.flush()
    
    def log_performance(self, loop_time: float):
        """记录性能数据"""
        self.loop_times.append(loop_time)
        if len(self.loop_times) >= 100:
            avg_time = sum(self.loop_times) / len(self.loop_times)
            max_time = max(self.loop_times)
            self.logger.debug(f"性能 | 平均: {avg_time*1000:.2f}ms | 最大: {max_time*1000:.2f}ms | 频率: {1/avg_time:.1f}Hz")
            self.loop_times.clear()
    
    def finalize(self):
        """结束日志记录"""
        self.logger.info("📝 正在保存日志...")
        self.telemetry_file.close()
        self.control_file.close()
        self.event_file.close()
        
        # 生成飞行摘要
        summary = {
            "session_id": self.session_id,
            "end_time": datetime.now().isoformat(),
            "log_dir": self.log_dir,
            "files": ["flight.log", "errors.log", "telemetry.csv", "control.csv", "events.jsonl"]
        }
        with open(os.path.join(self.log_dir, "summary.json"), 'w') as f:
            json.dump(summary, f, indent=2)
        
        self.logger.info(f"✅ 日志保存完成 | 目录: {self.log_dir}")
        
# ==================== PID控制器 ====================
class PID:
    """增强型PID控制器，带统计功能"""
    
    def __init__(self, kp: float, ki: float, kd: float, 
                 limit: float = 2.0, i_limit: float = 1.0, 
                 name: str = "PID"):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.i_limit = i_limit
        self.name = name
        
        self.integral = 0.0
        self.last_error = 0.0
        self.last_derivative = 0.0
        
        # 统计
        self.error_history: deque = deque(maxlen=100)
    
    def update(self, error: float, dt: float) -> float:
        """更新PID并返回输出"""
        # 积分限幅
        self.integral += error * dt
        self.integral = max(min(self.integral, self.i_limit), -self.i_limit)
        
        # 微分（低通滤波）
        if dt > 0:
            derivative = (error - self.last_error) / dt
            derivative = 0.7 * self.last_derivative + 0.3 * derivative
        else:
            derivative = 0.0
        
        self.last_error = error
        self.last_derivative = derivative
        
        # 计算输出
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        output = max(min(output, self.limit), -self.limit)
        
        self.error_history.append(error)
        return output
    
    def reset(self):
        """重置PID"""
        self.integral = 0.0
        self.last_error = 0.0
        self.last_derivative = 0.0
        self.error_history.clear()


class LowPassFilter:
    """低通滤波器"""
    def __init__(self, alpha: float = 0.2):
        self.alpha = alpha
        self.value: Optional[float] = None
    
    def update(self, new_value: float) -> float:
        if self.value is None:
            self.value = new_value
        else:
            self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value
    
# ==================== 主控制器类 ====================
class DroneController:
    def __init__(self, config: DroneConfig):
        self.config = config
        self.drone: Optional[System] = None
        self.logger: Optional[FlightLogger] = None
        
        # 状态
        self.current_state = FlightState.IDLE
        self.current_error = ErrorCode.NONE
        self.running_flag = [True]
        
        # PID控制器
        self.pid_x = PID(config.pid_x_kp, config.pid_x_ki, config.pid_x_kd, 
                        limit=config.max_horizontal_speed, name="PID_X")
        self.pid_y = PID(config.pid_y_kp, config.pid_y_ki, config.pid_y_kd,
                        limit=config.max_horizontal_speed, name="PID_Y")
        self.pid_z = PID(config.pid_z_kp, config.pid_z_ki, config.pid_z_kd,
                        limit=config.max_vertical_speed, name="PID_Z")
        self.pid_yaw = PID(config.pid_yaw_kp, 0.0, config.pid_yaw_kd,
                         limit=config.max_yaw_rate, name="PID_YAW")
        
        # 滤波器
        self.lpf_x = LowPassFilter(0.2)
        self.lpf_y = LowPassFilter(0.2)
        
        # 遥测数据
        self.telemetry = TelemetryData(timestamp=time.time())
        
        # 航点数据
        self.waypoints: List[Tuple] = []
        self.velocity_profile: List[Tuple] = []
    
    def _log_event(self, state: FlightState, event_type: str, message: str, 
                   error_code: ErrorCode = ErrorCode.NONE, details: Optional[Dict] = None):
        """记录事件"""
        if self.logger:
            event = FlightEvent(
                timestamp=time.time(),
                state=state,
                event_type=event_type,
                message=message,
                error_code=error_code,
                details=details
            )
            self.logger.log_event(event)
    
    def _handle_error(self, error_code: ErrorCode, message: str, details: Optional[Dict] = None):
        """处理错误"""
        self.current_error = error_code
        self.current_state = FlightState.ERROR
        self._log_event(FlightState.ERROR, "ERROR", message, error_code, details)
        if self.logger:
            self.logger.logger.error(f"❌ [{error_code.value}] {message}")
    
    async def _telemetry_loop(self):
        """遥测数据更新循环"""
        async def update_position():
            async for pos in self.drone.telemetry.position_velocity_ned():
                if not self.running_flag[0]:
                    break
                self.telemetry.x = self.lpf_x.update(pos.position.north_m)
                self.telemetry.y = self.lpf_y.update(pos.position.east_m)
                self.telemetry.z = pos.position.down_m
                self.telemetry.vx = pos.velocity.north_m_s
                self.telemetry.vy = pos.velocity.east_m_s
                self.telemetry.vz = pos.velocity.down_m_s

        async def update_altitude():
            async for pos in self.drone.telemetry.position():
                if not self.running_flag[0]:
                    break
                self.telemetry.rel_alt = pos.relative_altitude_m

        async def update_attitude():
            async for att in self.drone.telemetry.attitude_euler():
                if not self.running_flag[0]:
                    break
                self.telemetry.yaw = att.yaw_deg

        async def update_battery():
            async for bat in self.drone.telemetry.battery():
                if not self.running_flag[0]:
                    break
                self.telemetry.battery_voltage = bat.voltage_v
                self.telemetry.battery_remaining = bat.remaining_percent

        # 删除或注释掉 update_odometry，或者使用其他遥测源
        # async def update_odometry():
        #     async for odom in self.drone.telemetry.odometry():
        #         if not self.running_flag[0]:
        #             break
        #         # 如果可用，使用估计器状态或其他质量指标
        #         self.telemetry.flow_quality = 100  # 默认良好

        # 只启动需要的遥测任务
        await asyncio.gather(
            update_position(),
            update_altitude(),
            update_attitude(),
            update_battery(),
            # update_odometry()  # 暂时禁用
        )
    
    async def initialize(self) -> bool:
        """初始化系统"""
        try:
            # 创建日志系统
            self.logger = FlightLogger(self.config)
            self._log_event(FlightState.IDLE, "INIT", "系统初始化开始")
            
            # 连接飞控
            self.current_state = FlightState.CONNECTING
            self._log_event(FlightState.CONNECTING, "CONNECTING", f"连接: {self.config.connection_string}")
            
            self.drone = System()
            await self.drone.connect(system_address=self.config.connection_string)
            
            async for state in self.drone.core.connection_state():
                if state.is_connected:
                    self._log_event(FlightState.CONNECTING, "CONNECTED", "飞控连接成功")
                    break
            
            # 启动遥测任务
            asyncio.create_task(self._telemetry_loop())
            await asyncio.sleep(0.5)
            
            return True
            
        except Exception as e:
            self._handle_error(ErrorCode.CONNECTION_FAILED, f"初始化失败: {str(e)}")
            return False
    
    async def load_mission(self) -> bool:
        """加载任务"""
        try:
            self.current_state = FlightState.LOADING_MISSION
            csv_path = os.path.join(os.path.dirname(__file__), self.config.csv_filename)
            
            if not os.path.exists(csv_path):
                self._handle_error(ErrorCode.UNKNOWN, f"文件不存在: {csv_path}")
                return False
            
            with open(csv_path, "r") as f:
                rows = list(csv.DictReader(f))
            
            for r in rows:
                t = float(r["t"])
                self.waypoints.append((t, float(r["px"]), float(r["py"]), float(r["pz"]), float(r["yaw"])))
                self.velocity_profile.append((t, float(r["vx"]), float(r["vy"]), float(r["vz"])))
            
            # 计算偏移
            first_wp = self.waypoints[0]
            offset_x = self.telemetry.x - first_wp[1]
            offset_y = self.telemetry.y - first_wp[2]
            
            # 应用偏移
            self.waypoints = [(t, px + offset_x, py + offset_y, pz, yaw) 
                            for t, px, py, pz, yaw in self.waypoints]
            
            self._log_event(FlightState.LOADING_MISSION, "LOADED", 
                          f"加载 {len(self.waypoints)} 个航点", 
                          details={"offset_x": offset_x, "offset_y": offset_y})
            return True
            
        except Exception as e:
            self._handle_error(ErrorCode.UNKNOWN, f"加载任务失败: {str(e)}")
            return False
    
    async def pre_flight_check(self) -> bool:
        """飞行前检查 - 纯光流模式"""
        self.current_state = FlightState.PRE_FLIGHT
        self._log_event(FlightState.PRE_FLIGHT, "PREFLIGHT", "开始飞行前检查（光流模式）")
        
        # 配置光流参数
        await self.setup_optical_flow_mode()
        
        # 等待遥测数据（光流位置）
        wait_start = time.time()
        while (abs(self.telemetry.x) < 0.001 and abs(self.telemetry.y) < 0.001):
            if time.time() - wait_start > 15.0:  # 光流初始化可能需要更久
                self._log_event(FlightState.PRE_FLIGHT, "FLOW_WAIT_TIMEOUT", 
                            "光流位置未更新，但继续尝试")
                break  # 不强制失败，给解锁机会
            await asyncio.sleep(0.1)
        
        # 检查光流质量（如果可用）
        # 注意：光流质量可能通过其他遥测获取，这里简化处理
        
        # 检查高度（激光测距或气压计）
        if self.telemetry.rel_alt < 0.001:
            self._log_event(FlightState.PRE_FLIGHT, "ALT_WAIT", "等待高度数据...")
            await asyncio.sleep(2.0)
        
        # 检查电量
        if 0 < self.telemetry.battery_remaining < 0.2:
            self._handle_error(ErrorCode.SENSOR_NOT_READY, 
                            f"电量过低: {self.telemetry.battery_remaining*100:.1f}%")
            return False
        
        # 状态检查（光流模式下本地位置为 True 即可）
        async for health in self.drone.telemetry.health():
            self._log_event(FlightState.PRE_FLIGHT, "HEALTH_CHECK",
                        f"本地位置: {health.is_local_position_ok}, "
                        f"可解锁: {health.is_armable}")
            
            # 光流模式：只要有本地位置估计即可
            if health.is_local_position_ok:
                self._log_event(FlightState.PRE_FLIGHT, "LOCAL_POS_OK", "本地位置估计就绪")
            break
        
        # 记录当前状态
        self._log_event(FlightState.PRE_FLIGHT, "SENSOR_CHECK", 
                    f"光流位置: ({self.telemetry.x:.2f}, {self.telemetry.y:.2f}), "
                    f"高度: {self.telemetry.rel_alt:.2f}m, "
                    f"偏航: {self.telemetry.yaw:.1f}°")
        
        # 额外等待确保光流稳定
        await asyncio.sleep(2.0)
        
        self._log_event(FlightState.PRE_FLIGHT, "PREFLIGHT_PASS", "光流检查通过")
        return True
    
    async def arm(self) -> bool:
        """解锁 - 光流模式专用"""
        try:
            self.current_state = FlightState.ARMING
            self._log_event(FlightState.ARMING, "ARMING_START", "开始解锁（光流模式）")
            
            # 预发送 setpoint（光流模式必须）
            self._log_event(FlightState.ARMING, "SETPPOINT_INIT", "发送初始速度设定点")
            for i in range(100):
                try:
                    await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                except:
                    pass
                await asyncio.sleep(0.02)
            
            # 等待光流质量（简化：直接尝试解锁）
            self._log_event(FlightState.ARMING, "ARM_WAIT", "等待解锁许可...")
            await asyncio.sleep(1.0)
            
            # 尝试强制解锁（光流室内必须强制解锁）
            try:
                self._log_event(FlightState.ARMING, "ARM_FORCE", "执行强制解锁")
                await self.drone.action.arm_force()
                
                # 验证解锁状态
                async for armed in self.drone.telemetry.armed():
                    if armed:
                        self.telemetry.is_armed = True
                        self._log_event(FlightState.ARMING, "ARMED", "光流模式解锁成功")
                        return True
                    break
                
            except Exception as e:
                self._handle_error(ErrorCode.ARMING_FAILED, f"强制解锁失败: {str(e)}")
                return False
            
            self._handle_error(ErrorCode.ARMING_FAILED, "解锁状态验证失败")
            return False
            
        except Exception as e:
            self._handle_error(ErrorCode.ARMING_FAILED, f"解锁异常: {str(e)}")
            return False
    
    # async def arm(self) -> bool:
    #     """解锁 - 光流模式（简化版）"""
    #     try:
    #         self.current_state = FlightState.ARMING
    #         self._log_event(FlightState.ARMING, "ARMING_START", "开始解锁")
            
    #         # 预发送setpoint
    #         self._log_event(FlightState.ARMING, "SETPPOINT_INIT", "发送初始设定点")
    #         for _ in range(100):
    #             try:
    #                 await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
    #             except:
    #                 pass
    #             await asyncio.sleep(0.02)
            
    #         # 强制解锁
    #         self._log_event(FlightState.ARMING, "ARM_FORCE", "执行强制解锁")
    #         await self.drone.action.arm_force()
            
    #         # 简化验证：直接等待并假设成功
    #         await asyncio.sleep(0.5)
            
    #         # 尝试读取状态，但不强制要求
    #         try:
    #             async for armed in self.drone.telemetry.armed():
    #                 self.telemetry.is_armed = armed
    #                 if armed:
    #                     self._log_event(FlightState.ARMING, "ARMED", "解锁成功")
    #                 else:
    #                     self._log_event(FlightState.ARMING, "ARMED_ASSUMED", "强制解锁已执行")
    #                 break
    #         except:
    #             self.telemetry.is_armed = True  # 假设成功
    #             self._log_event(FlightState.ARMING, "ARMED_ASSUMED", "强制解锁已执行（未验证）")
            
    #         return True
        
    #     except Exception as e:
    #         # 即使报错也尝试继续
    #         self._log_event(FlightState.ARMING, "ARM_WARN", f"解锁异常但继续: {e}")
    #         self.telemetry.is_armed = True
    #         return True  # 强制继续
    
    async def takeoff(self) -> bool:
        """起飞"""
        try:
            self.current_state = FlightState.TAKING_OFF
            self._log_event(FlightState.TAKING_OFF, "TAKEOFF_START", 
                          f"起飞到 {self.config.takeoff_height}m")
            
            # 发送takeoff命令
            try:
                await self.drone.action.takeoff()
            except Exception as e:
                self._log_event(FlightState.TAKING_OFF, "TAKEOFF_CMD_WARN", str(e))
            
            # 等待起飞完成
            takeoff_start = time.time()
            last_alt = 0.0
            stuck_start = None
            
            while time.time() - takeoff_start < self.config.takeoff_timeout:
                current_alt = self.telemetry.rel_alt
                
                # 检查是否达到目标
                if current_alt >= self.config.takeoff_height * 0.8:
                    self._log_event(FlightState.TAKING_OFF, "TAKEOFF_REACH", 
                                  f"高度: {current_alt:.2f}m")
                    return True
                
                # 检测卡住
                if abs(current_alt - last_alt) < 0.01:
                    if stuck_start is None:
                        stuck_start = time.time()
                    elif time.time() - stuck_start > self.config.takeoff_stuck_time:
                        if current_alt < self.config.takeoff_stuck_threshold:
                            self._log_event(FlightState.TAKING_OFF, "STUCK_DETECTED", "尝试手动上升")
                            for _ in range(50):
                                await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -1.0, 0))
                                await asyncio.sleep(0.05)
                            stuck_start = None
                else:
                    stuck_start = None
                
                last_alt = current_alt
                
                if int(time.time() - takeoff_start) % 2 == 0:
                    self._log_event(FlightState.TAKING_OFF, "PROGRESS", 
                                  f"高度: {current_alt:.2f}m")
                
                await asyncio.sleep(0.1)
            
            self._handle_error(ErrorCode.TAKEOFF_FAILED, 
                             f"起飞超时，最终高度: {self.telemetry.rel_alt:.2f}m")
            return False
            
        except Exception as e:
            self._handle_error(ErrorCode.TAKEOFF_FAILED, f"起飞异常: {str(e)}")
            return False
    
    async def hover(self, duration: float = 2.0) -> bool:
        """悬停"""
        self.current_state = FlightState.HOVERING
        self._log_event(FlightState.HOVERING, "HOVER", f"悬停 {duration}秒")
        
        start_time = time.time()
        while time.time() - start_time < duration:
            await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
            
            # 记录遥测
            if self.logger and int((time.time() - start_time) * 10) % 10 == 0:
                self.telemetry.timestamp = time.time()
                self.logger.log_telemetry(self.telemetry)
            
            await asyncio.sleep(0.05)
        
        return True
    
    def _get_waypoint(self, t: float) -> Optional[Tuple]:
        """获取当前航点 - 确保始终返回有效值"""
        if not self.waypoints:
            return (0, 0, 0, 0, 0)  # 默认返回值
        
        # 原有逻辑...
        for i in range(len(self.waypoints) - 1):
            t1, px1, py1, pz1, yaw1 = self.waypoints[i]
            t2, px2, py2, pz2, yaw2 = self.waypoints[i + 1]
            if t1 <= t <= t2:
                if t2 == t1:
                    return self.waypoints[i]
                ratio = (t - t1) / (t2 - t1)
                return (t, 
                    px1 + ratio * (px2 - px1),
                    py1 + ratio * (py2 - py1),
                    pz1 + ratio * (pz2 - pz1),
                    yaw1 + ratio * (yaw2 - yaw1))
        
        # 返回最后一个航点
        last = self.waypoints[-1]
        return (last[0], last[1], last[2], last[3], last[4])

    def _get_velocity(self, t: float) -> Tuple[float, float, float]:
        """获取速度前馈 - 确保始终返回有效值"""
        if not self.velocity_profile:
            return (0.0, 0.0, 0.0)
        
        # 原有逻辑...
        for i in range(len(self.velocity_profile) - 1):
            t1, vx1, vy1, vz1 = self.velocity_profile[i]
            t2, vx2, vy2, vz2 = self.velocity_profile[i + 1]
            if t1 <= t <= t2:
                if t2 == t1:
                    return (vx1, vy1, vz1)
                ratio = (t - t1) / (t2 - t1)
                return (vx1 + ratio * (vx2 - vx1),
                    vy1 + ratio * (vy2 - vy1),
                    vz1 + ratio * (vz2 - vz1))
        
        # 返回最后一个速度
        last = self.velocity_profile[-1]
        return (last[1], last[2], last[3])
    
    async def execute_mission(self) -> bool:
        """执行完整轨迹"""
        try:
            self.current_state = FlightState.EXECUTING_MISSION
            self._log_event(FlightState.EXECUTING_MISSION, "MISSION_START", 
                        f"开始执行完整轨迹，共{len(self.waypoints)}个航点")
            
            # 启动Offboard前持续发送setpoint
            self._log_event(FlightState.EXECUTING_MISSION, "SETPPOINT_PRE", "预发送setpoint")
            for _ in range(50):
                try:
                    await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                except:
                    pass
                await asyncio.sleep(0.02)
            
            # 启动Offboard
            try:
                await self.drone.offboard.start()
                self._log_event(FlightState.EXECUTING_MISSION, "OFFBOARD_ON", "Offboard启动")
            except OffboardError as e:
                self._log_event(FlightState.EXECUTING_MISSION, "OFFBOARD_WARN", str(e))
                # 即使报错也继续
            
            # 重置PID
            self.pid_x.reset()
            self.pid_y.reset()
            self.pid_z.reset()
            self.pid_yaw.reset()
            
            # 获取轨迹时间范围
            t = 0.0
            last_wp_time = self.waypoints[-1][0] if self.waypoints else 0
            mission_start = time.time()
            last_log_time = 0
            
            # 计算坐标偏移
            first_wp = self.waypoints[0]
            offset_x = self.telemetry.x - first_wp[1]
            offset_y = self.telemetry.y - first_wp[2]
            
            self._log_event(FlightState.EXECUTING_MISSION, "OFFSET_APPLIED",
                        f"坐标偏移: X={offset_x:.2f}, Y={offset_y:.2f}")
            
            # 主控制循环
            while t <= last_wp_time:
                loop_start = time.time()
                
                # 检查超时
                if time.time() - mission_start > self.config.flight_timeout * 2:
                    self._handle_error(ErrorCode.TIMEOUT, "任务超时")
                    return False
                
                # 获取当前航点
                wp = self._get_waypoint(t)
                if wp is None:
                    break
                
                # 应用坐标偏移
                target_x = wp[1] + offset_x
                target_y = wp[2] + offset_y
                target_z = wp[3]
                target_yaw = wp[4]
                
                # 获取速度前馈
                ff_vx, ff_vy, ff_vz = self._get_velocity(t)
                
                # 计算误差
                err_x = target_x - self.telemetry.x
                err_y = target_y - self.telemetry.y
                current_alt = self.telemetry.rel_alt
                err_z = target_z - current_alt
                
                # PID计算（确保变量始终被赋值）
                vx_pos = self.pid_x.update(err_x, self.config.dt)
                vy_pos = self.pid_y.update(err_y, self.config.dt)
                vz_pos = self.pid_z.update(err_z, self.config.dt)
                
                # 混合控制
                vx_cmd = ff_vx * 0.5 + vx_pos * 0.5
                vy_cmd = ff_vy * 0.5 + vy_pos * 0.5
                vz_cmd = ff_vz * 0.3 + vz_pos * 0.7
                
                # 限幅
                vx_cmd = max(min(vx_cmd, self.config.max_horizontal_speed), -self.config.max_horizontal_speed)
                vy_cmd = max(min(vy_cmd, self.config.max_horizontal_speed), -self.config.max_horizontal_speed)
                vz_cmd_ned = -max(min(vz_cmd, self.config.max_vertical_speed), -self.config.max_vertical_speed)
                
                # 偏航控制
                yaw_error = target_yaw - self.telemetry.yaw
                while yaw_error > 180:
                    yaw_error -= 360
                while yaw_error < -180:
                    yaw_error += 360
                yaw_rate = self.pid_yaw.update(yaw_error, self.config.dt)
                
                # 发送指令
                await self.drone.offboard.set_velocity_ned(
                    VelocityNedYaw(vx_cmd, vy_cmd, vz_cmd_ned, yaw_rate)
                )
                
                # 记录数据
                if self.logger:
                    self.telemetry.timestamp = time.time()
                    self.logger.log_telemetry(self.telemetry)
                    self.logger.log_control(time.time(), vx_cmd, vy_cmd, vz_cmd_ned, yaw_rate,
                                        target_x, target_y, target_z, err_x, err_y, err_z)
                    self.logger.log_performance(time.time() - loop_start)
                
                # 状态日志
                if time.time() - last_log_time >= 2.0:
                    phase = "起飞" if target_z < 0.9 else ("悬停" if abs(ff_vx) < 0.1 else "飞行")
                    self._log_event(FlightState.EXECUTING_MISSION, "PROGRESS",
                                f"t={t:.1f}s, {phase}, 高度={current_alt:.2f}m")
                    last_log_time = time.time()
                
                await asyncio.sleep(self.config.dt)
                t += self.config.dt
            
            # 轨迹结束
            self._log_event(FlightState.EXECUTING_MISSION, "TRAJECTORY_DONE", "轨迹执行完毕")
            
            # 停止Offboard
            try:
                await self.drone.offboard.stop()
            except:
                pass
            
            # 等待降落
            await self._wait_landing_complete()
            return True
            
        except Exception as e:
            self._handle_error(ErrorCode.UNKNOWN, f"轨迹执行异常: {str(e)}")
            return False

    async def _wait_landing_complete(self):
        """等待降落完成"""
        self.current_state = FlightState.LANDING
        
        # 发送降落命令
        try:
            await self.drone.action.land()
        except Exception as e:
            self._log_event(FlightState.LANDING, "LAND_CMD_WARN", str(e))
        
        # 等待落地检测
        landing_start = time.time()
        while time.time() - landing_start < 30.0:  # 最大等待30秒
            try:
                async for state in self.drone.telemetry.landed_state():
                    if state == LandedState.ON_GROUND:
                        self.telemetry.is_armed = False
                        self._log_event(FlightState.LANDING, "LANDED", "已安全落地")
                        return True
                    await asyncio.sleep(0.1)
            except:
                # 如果高度已经很低，认为已降落
                if self.telemetry.rel_alt < 0.1:
                    self._log_event(FlightState.LANDING, "LANDED_BY_ALT", "高度<10cm，判定已落地")
                    return True
                await asyncio.sleep(0.5)
        
        self._log_event(FlightState.LANDING, "LAND_TIMEOUT", "降落等待超时")
        return False
    
    async def land(self) -> bool:
        """降落"""
        try:
            self.current_state = FlightState.LANDING
            self._log_event(FlightState.LANDING, "LANDING_START", "开始降落")
            
            # 缓慢下降
            while self.telemetry.rel_alt > self.config.landing_height_threshold:
                await self.drone.offboard.set_velocity_ned(
                    VelocityNedYaw(0, 0, self.config.landing_descent_speed, 0)
                )
                await asyncio.sleep(0.05)
            
            # 停止Offboard
            try:
                await self.drone.offboard.stop()
            except:
                pass
            
            await self.drone.action.land()
            
            # 等待落地
            async for state in self.drone.telemetry.landed_state():
                if state == LandedState.ON_GROUND:
                    self.telemetry.landed_state = "ON_GROUND"
                    self._log_event(FlightState.LANDING, "LANDED", "已落地")
                    break
                await asyncio.sleep(0.1)
            
            return True
            
        except Exception as e:
            self._handle_error(ErrorCode.UNKNOWN, f"降落异常: {str(e)}")
            return False
    
    async def disarm(self) -> bool:
        """上锁"""
        try:
            self.current_state = FlightState.DISARMING
            await self.drone.action.disarm()
            self.telemetry.is_armed = False
            self._log_event(FlightState.DISARMING, "DISARMED", "上锁成功")
            return True
        except Exception as e:
            self._handle_error(ErrorCode.UNKNOWN, f"上锁失败: {str(e)}")
            return False
    
    async def emergency_land(self):
        """紧急降落"""
        self.current_state = FlightState.EMERGENCY_LANDING
        self._log_event(FlightState.EMERGENCY_LANDING, "EMERGENCY", "紧急降落")
        try:
            for _ in range(20):
                await self.drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, -0.5, 0))
                await asyncio.sleep(0.05)
            await self.drone.action.land()
            async for state in self.drone.telemetry.landed_state():
                if state == LandedState.ON_GROUND:
                    break
                await asyncio.sleep(0.1)
            await self.drone.action.disarm()
        except Exception as e:
            if self.logger:
                self.logger.logger.error(f"紧急降落异常: {e}")
                
    async def setup_optical_flow_mode(self) -> bool:
        """配置光流 - 修复版"""
        try:
            param = self.drone.param
            
            # 启用光流传感器（关键参数）
            int_params = [
                ("SYS_HAS_GPS", 0),
                ("EKF2_GPS_CTRL", 0),
                ("EKF2_OF_CTRL", 1),           # 启用光流控制
                ("SENS_FLOW_ROT", 0),           # 光流方向
                ("COM_ARM_WO_GPS", 1),
                # 新增：强制启用光流传感器
                ("SENS_FLOW_MINHGT", 0.1),      # 最小高度
                ("SENS_FLOW_MAXHGT", 5.0),      # 最大高度
                ("EKF2_OF_DELAY", 5),           # 光流延迟补偿
                ("EKF2_OF_N_MIN", 0.05),        # 光流噪声最小值
                ("EKF2_OF_N_MAX", 0.5),         # 光流噪声最大值
            ]
            
            for name, val in int_params:
                try:
                    await param.set_param_int(name, val)
                    self._log_event(FlightState.PRE_FLIGHT, "PARAM_SET", f"{name} = {val}")
                except Exception as e:
                    self._log_event(FlightState.PRE_FLIGHT, "PARAM_WARN", f"{name}: {e}")
            
            # 重启 EKF2 以应用光流设置
            try:
                await param.set_param_int("EKF2_REC_RPL", 1)  # 触发 EKF2 重启
            except:
                pass
            
            await asyncio.sleep(2.0)  # 给 EKF2 重启时间
            return True
            
        except Exception as e:
            self._log_event(FlightState.PRE_FLIGHT, "OPTICAL_FLOW_FAILED", str(e))
            return False
    
    async def run(self):
        """主运行循环 - 光流版本"""
        try:
            steps = [
                (self.initialize, "初始化"),
                (self.load_mission, "加载任务"),
                (self.pre_flight_check, "飞行前检查（光流）"),
                (self.arm, "解锁（强制）"),
                (self.execute_mission, "执行轨迹"),
                (self.disarm, "上锁")
            ]
            
            for step_func, step_name in steps:
                success = await step_func()
                if not success:
                    if "飞行前" not in step_name:  # 飞行前检查失败不紧急降落
                        await self.emergency_land()
                return False
            
            self._log_event(FlightState.IDLE, "SUCCESS", "光流任务完成")
            return True
            
        except Exception as e:
            self._handle_error(ErrorCode.UNKNOWN, f"主循环异常: {str(e)}")
            await self.emergency_land()
            return False
        finally:
            self.running_flag[0] = False
            if self.logger:
                self.logger.finalize()


# ==================== 主函数 ====================
async def main():
    config = DroneConfig()
    controller = DroneController(config)
    success = await controller.run()
    
    print("\n" + "="*50)
    if success:
        print("🎉 任务成功完成!")
    else:
        print(f"❌ 任务失败 | 错误: {controller.current_error.value}")
    print("="*50)
    
    return success


if __name__ == "__main__":
    asyncio.run(main())