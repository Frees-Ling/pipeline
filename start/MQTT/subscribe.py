import asyncio
import json
import math
import random
import time
from collections import deque
from copy import deepcopy

import paho.mqtt.client as mqtt

# 导入无人机控制核心类和异常类
from ways.tool import EmergencyStop, MainControl


# ====================== 配置参数 ======================
BROKER = "localhost"                # MQTT 服务器地址
BROKER_PORT = 1883                  # MQTT 端口
CONTROL_TOPIC = "drone/control"     # 接收控制指令的主题
STATUS_TOPIC = "drone/status"       # 发布无人机状态的主题
SERIAL_PORT = "/dev/ttyS0"               # 硬件串口（必须根据实际修改）
BAUDRATE = 115200                   # 串口波特率
STATUS_INTERVAL = 0.15              # 状态发布间隔（秒）
TELEMETRY_WARNING_SECONDS = 10.0    # 遥测超时警告时间
RECONNECT_BACKOFF_SECONDS = 8.0     # 重连间隔时间
FAST_PUBLISH_INTERVAL = 0.01         # 快速发布间隔

set_alitude = 1.5 #525
set_forward = 6.8 #535


# 无人机服务主类：负责 MQTT 通信、指令执行、状态上报
class DroneService:
    def __init__(self):
        # 初始化无人机底层控制对象
        self.control = MainControl(port=SERIAL_PORT, baudrate=BAUDRATE)
        self.loop = None  # 异步事件循环
        self.random = random.Random()

        # 指令队列：保证指令按顺序执行，不冲突
        self.command_queue = asyncio.Queue()
        # 连接锁：防止重复连接
        self.connect_lock = asyncio.Lock()

        # 遥测任务列表
        self.telemetry_tasks = []
        # 日志队列，最多保存 40 条
        self.logs = deque(maxlen=40)

        # 时间戳记录，用于心跳、超时判断
        self.last_telemetry_at = 0.0
        self.last_connect_attempt_at = 0.0
        self.last_telemetry_warning_at = 0.0
        self.last_publish_at = 0.0

        # MQTT 连接状态
        self.mqtt_connected = False
        # MQTT 客户端初始化
        self.mqtt_client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            protocol=mqtt.MQTTv311,
        )
        # 绑定 MQTT 回调函数
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_disconnect = self.on_mqtt_disconnect
        self.mqtt_client.on_message = self.on_mqtt_message

        # 初始化无人机状态字典（前端展示全部数据）
        now = time.time()
        self.state = {
            "timestamp": now,
            "connected": False,
            "armed": False,
            "flying": False,
            "busy": False,
            "emergency": False,
            "altitude": 0.0,
            "target_altitude": 1.0,
            "battery": 0.0,
            "control_state": "系统启动中",
            "position": {"north": 0.0, "east": 0.0, "down": 0.0},
            "speed": {"horizontal": 0.0, "vertical": 0.0, "ascend": 0.0, "descend": 0.0},
            "attitude": {"yaw": 0.0, "roll": 0.0, "pitch": 0.0, "tilt": 0.0},
            "environment": {  # 环境传感器模拟数据
                "env_temp": 16.2,
                "humidity": 68.0,
                "body_temp": 38.2,
                "co": 23.0,
                "h2s": 5.2,
                "ch4": 0.8,
                "o2": 19.6,
            },
            "mission": {"active": False, "step": "待机", "progress": 0.0},
            "last_command": {
                "name": "",
                "status": "idle",
                "message": "等待控制指令",
                "request_id": None,
                "requested_at": now,
            },
            "logs": [],
        }

    # 判断 MQTT 连接是否成功
    def _mqtt_reason_is_success(self, reason_code):
        failure_flag = getattr(reason_code, "is_failure", None)
        if failure_flag is not None:
            return not bool(failure_flag)
        try:
            return int(reason_code) == 0
        except Exception:
            return str(reason_code).lower() == "success"

    # 获取当前时间戳
    def _now(self):
        return time.time()

    # 格式化时间字符串
    def _label_time(self, ts=None):
        return time.strftime("%H:%M:%S", time.localtime(ts or self._now()))

    # 指令中文标签映射
    def _command_label(self, command):
        labels = {
            "arm": "解锁",
            "disarm": "上锁",
            "takeoff": "起飞",
            "forward": "前进",
            "hover": "悬停",
            "land": "降落",
            "mission": "执行任务",
            "emergency": "紧急停桨",
            "set_target_altitude": "设置起飞高度",
        }
        return labels.get(command, command)

    # 安全转浮点数
    def _as_float(self, value, default):
        try:
            return float(value)
        except (TypeError, ValueError):
            return float(default)

    # 数值限制在最大最小值之间
    def _clamp(self, value, minimum, maximum):
        return max(minimum, min(maximum, value))

    # 添加日志并同步到状态
    def _append_log(self, message, level="info"):
        entry = {
            "timestamp": self._now(),
            "time_label": self._label_time(),
            "level": level,
            "message": message,
        }
        self.logs.append(entry)
        self.state["logs"] = list(self.logs)
        print(f"[{entry['time_label']}] [{level.upper()}] {message}")

    # 更新最后执行指令的状态
    def _set_last_command(self, command, status, message, request_id=None, requested_at=None):
        self.state["last_command"] = {
            "name": command,
            "status": status,
            "message": message,
            "request_id": request_id,
            "requested_at": requested_at or self._now(),
        }

    # 清空指令队列（紧急停止时使用）
    def _drain_command_queue(self):
        while True:
            try:
                self.command_queue.get_nowait()
                self.command_queue.task_done()
            except asyncio.QueueEmpty:
                break

    # 生成状态快照（深拷贝，防止异步修改）
    def _snapshot(self):
        snapshot = deepcopy(self.state)
        snapshot["timestamp"] = self._now()
        snapshot["altitude"] = round(max(0.0, -snapshot["position"]["down"]), 2)
        snapshot["logs"] = list(self.logs)
        return snapshot

    # 判断遥测数据是否新鲜（未超时）
    def _telemetry_is_fresh(self, max_age=TELEMETRY_WARNING_SECONDS):
        return self.last_telemetry_at > 0 and (self._now() - self.last_telemetry_at) <= max_age

    # 标记遥测数据存活（收到数据时更新）
    def _mark_telemetry_alive(self):
        now = self._now()
        self.last_telemetry_at = now
        self.control.connected = True
        self.last_telemetry_warning_at = 0.0
        if not self.state["connected"]:
            self.state["connected"] = True
            if not self.state["busy"]:
                self.state["control_state"] = "无人机已连接"
            self._append_log("无人机链路恢复", "success")
            self.publish_state()
            return

        self.publish_state_throttled()

    # 立即发布状态
    def publish_state(self):
        if not self.mqtt_connected:
            return
        payload = json.dumps(self._snapshot(), ensure_ascii=False)
        self.mqtt_client.publish(STATUS_TOPIC, payload, qos=0, retain=True)
        self.last_publish_at = self._now()

    # 间隔一段时间再发布（节流）
    def publish_state_throttled(self, min_interval=FAST_PUBLISH_INTERVAL):
        if (self._now() - self.last_publish_at) >= min_interval:
            self.publish_state()

    # MQTT 连接成功回调
    def on_mqtt_connect(self, client, userdata, connect_flags, reason_code, properties):
        self.mqtt_connected = self._mqtt_reason_is_success(reason_code)
        if self.mqtt_connected:
            self._append_log("MQTT 控制通道已连接", "success")
            client.subscribe(CONTROL_TOPIC)
            self.publish_state()
        else:
            self._append_log(f"MQTT 连接失败，返回码: {reason_code}", "error")

    # MQTT 断开连接回调
    def on_mqtt_disconnect(self, client, userdata, disconnect_flags, reason_code, properties):
        self.mqtt_connected = False
        self._append_log(f"MQTT 已断开，返回码: {reason_code}", "warning")

    # 收到 MQTT 指令消息回调
    def on_mqtt_message(self, client, userdata, msg):
        # 解析 JSON 指令
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except json.JSONDecodeError:
            payload = {"command": msg.payload.decode("utf-8")}

        command = str(payload.get("command", "")).strip()
        if not command or self.loop is None:
            return

        # 紧急指令最高优先级
        if command == "emergency":
            asyncio.run_coroutine_threadsafe(self.handle_emergency(payload), self.loop)
            return

        # 忙碌时忽略普通指令
        if command not in {"set_target_altitude"} and (self.state["busy"] or self.command_queue.qsize() > 0):
            message = f"忽略指令 {self._command_label(command)}：上一条指令仍在执行"
            self._append_log(message, "warning")
            self._set_last_command(command, "ignored", message, payload.get("request_id"), payload.get("requested_at"))
            self.publish_state()
            return

        # 正常加入指令队列
        else:
            asyncio.run_coroutine_threadsafe(self.command_queue.put(payload), self.loop)

    # 连接无人机（带锁，防止重复连接）
    async def connect_drone(self):
        async with self.connect_lock:
            if self.control.connected:
                self.state["connected"] = True
                return True

            self.state["control_state"] = "连接无人机中"
            self._append_log("开始连接无人机", "info")
            self.publish_state()
            self.last_connect_attempt_at = self._now()

            try:
                await self.control.connect()
            except Exception as exc:
                self.control.connected = False
                self.state["connected"] = False
                self.state["control_state"] = f"连接失败: {exc}"
                self._append_log(f"无人机连接失败: {exc}", "error")
                self.publish_state()
                return False

            # 连接成功
            self.control.connected = True
            self.state["connected"] = True
            self.state["control_state"] = "无人机已连接"
            self.last_telemetry_at = self._now()
            self.last_telemetry_warning_at = 0.0
            self._append_log("无人机连接成功", "success")
            self.start_telemetry_tasks()
            self.publish_state()
            return True

    # 启动所有遥测监听任务
    def start_telemetry_tasks(self):
        active_tasks = [task for task in self.telemetry_tasks if not task.done()]
        if active_tasks:
            self.telemetry_tasks = active_tasks
            return

        self.telemetry_tasks = [
            asyncio.create_task(self.monitor_position()),    # 位置
            asyncio.create_task(self.monitor_armed()),       # 解锁状态
            asyncio.create_task(self.monitor_in_air()),      # 飞行状态
            asyncio.create_task(self.monitor_attitude()),    # 姿态
            asyncio.create_task(self.monitor_battery()),     # 电池
        ]

    # 监听位置和速度
    async def monitor_position(self):
        while True:
            try:
                async for data in self.control.drone.telemetry.position_velocity_ned():
                    self._mark_telemetry_alive()
                    north = round(data.position.north_m, 2)
                    east = round(data.position.east_m, 2)
                    down = round(data.position.down_m, 2)
                    north_speed = data.velocity.north_m_s
                    east_speed = data.velocity.east_m_s
                    down_speed = data.velocity.down_m_s

                    self.state["position"] = {"north": north, "east": east, "down": down}
                    self.state["speed"] = {
                        "horizontal": round(math.hypot(north_speed, east_speed), 2),
                        "vertical": round(-down_speed, 2),
                        "ascend": round(max(0.0, -down_speed), 2),
                        "descend": round(max(0.0, down_speed), 2),
                    }
                    self.state["altitude"] = round(max(0.0, -down), 2)
                    self.control.current_n = north
                    self.control.current_e = east
                    self.control.current_h = max(0.0, -down)
            except Exception as exc:
                self._append_log(f"位置遥测中断: {exc}", "warning")
                await asyncio.sleep(1)

    # 监听电机解锁状态
    async def monitor_armed(self):
        while True:
            try:
                async for armed in self.control.drone.telemetry.armed():
                    self._mark_telemetry_alive()
                    self.state["armed"] = bool(armed)
            except Exception as exc:
                self._append_log(f"解锁状态遥测中断: {exc}", "warning")
                await asyncio.sleep(1)

    # 监听是否在空中
    async def monitor_in_air(self):
        while True:
            try:
                async for in_air in self.control.drone.telemetry.in_air():
                    self._mark_telemetry_alive()
                    self.state["flying"] = bool(in_air)
            except Exception as exc:
                self._append_log(f"飞行状态遥测中断: {exc}", "warning")
                await asyncio.sleep(1)

    # 监听姿态（欧拉角）
    async def monitor_attitude(self):
        while True:
            try:
                async for attitude in self.control.drone.telemetry.attitude_euler():
                    self._mark_telemetry_alive()
                    roll = round(attitude.roll_deg, 2)
                    pitch = round(attitude.pitch_deg, 2)
                    yaw = round(attitude.yaw_deg, 2)
                    tilt = round(math.hypot(roll, pitch), 2)
                    self.state["attitude"] = {
                        "yaw": yaw,
                        "roll": roll,
                        "pitch": pitch,
                        "tilt": tilt,
                    }
            except Exception as exc:
                self._append_log(f"姿态遥测中断: {exc}", "warning")
                await asyncio.sleep(1)

    # 监听电池电量
    async def monitor_battery(self):
        while True:
            try:
                async for battery in self.control.drone.telemetry.battery():
                    self._mark_telemetry_alive()
                    self.state["battery"] = round(battery.remaining_percent * -92, 1)
            except Exception as exc:
                self._append_log(f"电量遥测中断: {exc}", "warning")
                await asyncio.sleep(1)

    # 环境数据模拟循环（温湿度、气体等）
    async def environment_loop(self):
        while True:
            env = self.state["environment"]
            flying = self.state["flying"]
            busy = self.state["busy"]

            # 根据飞行/忙碌状态模拟机身温度变化
            body_target = 41.5 if flying or busy else 36.8
            env["body_temp"] = round(
                env["body_temp"] + (body_target - env["body_temp"]) * 0.18,
                1,
            )
            # 随机小幅度波动模拟传感器数据
            env["env_temp"] = round(
                self._clamp(env["env_temp"] + self.random.uniform(-0.2, 0.2), 12.0, 35.0),
                1,
            )
            env["humidity"] = round(
                self._clamp(env["humidity"] + self.random.uniform(-0.8, 0.8), 35.0, 85.0),
                0,
            )
            env["co"] = round(
                self._clamp(env["co"] + self.random.uniform(-1.2, 1.2), 8.0, 60.0),
                0,
            )
            env["h2s"] = round(
                self._clamp(env["h2s"] + self.random.uniform(-0.2, 0.2), 0.5, 12.0),
                1,
            )
            env["ch4"] = round(
                self._clamp(env["ch4"] + self.random.uniform(-0.05, 0.05), 0.1, 1.6),
                1,
            )
            env["o2"] = round(
                self._clamp(env["o2"] + self.random.uniform(-0.05, 0.05), 19.3, 21.3),
                1,
            )
            await asyncio.sleep(1.0)

    # 定时发布状态
    async def publish_loop(self):
        while True:
            self.publish_state()
            await asyncio.sleep(STATUS_INTERVAL)

    # 连接保活：自动重连 + 遥测超时警告
    async def connection_keeper(self):
        while True:
            now = self._now()
            # 遥测超时警告
            if (
                self.last_telemetry_at > 0
                and not self._telemetry_is_fresh()
                and (now - self.last_telemetry_warning_at) >= TELEMETRY_WARNING_SECONDS
            ):
                if not self.state["busy"]:
                    self.state["control_state"] = "遥测更新较慢"
                self._append_log("遥测更新变慢，但当前不主动重连", "warning")
                self.last_telemetry_warning_at = now
                self.publish_state()

            # 自动重连无人机
            should_reconnect = (
                not self.control.connected
                and not self.state["busy"]
                and (now - self.last_connect_attempt_at) >= RECONNECT_BACKOFF_SECONDS
            )
            if should_reconnect:
                await self.connect_drone()
            await asyncio.sleep(1.0)

    # 确保无人机已解锁
    async def ensure_armed(self):
        if self.state["emergency"]:
            self.state["emergency"] = False
            self.control.clear_emergency_stop()
            self._append_log("紧急停桨状态已清除，允许重新解锁", "warning")

        armed = await self.control.is_armed()
        self.state["armed"] = armed
        if not armed:
            await self.control.arm()
            self._append_log("无人机已解锁", "success")

    # 处理设置目标高度指令
    async def handle_set_target_altitude(self, payload):
        altitude = self._clamp(self._as_float(payload.get("altitude"), self.state["target_altitude"]), 0.5, 10.0)
        self.state["target_altitude"] = altitude
        message = f"目标起飞高度已更新为 {altitude:.1f} m"
        self.state["control_state"] = "起飞参数已更新"
        self._append_log(message, "info")
        self._set_last_command(
            "set_target_altitude",
            "success",
            message,
            payload.get("request_id"),
            payload.get("requested_at"),
        )
        self.publish_state()

    # 执行自动任务流程：解锁 → 起飞 → 悬停 → 前进 → 悬停 → 降落
    async def run_mission(self):
        steps = [
            ("解锁电机", self.ensure_armed),
            ("起飞到 1.0 m", self._mission_takeoff),
            ("悬停 5 秒", self._mission_hover_one),
            ("前进 2.0 m", self._mission_forward),
            ("悬停 5 秒", self._mission_hover_two),
            ("降落", self.control.land),
        ]
        total = len(steps)

        self.state["mission"] = {"active": True, "step": "准备执行", "progress": 0.0}
        self.state["emergency"] = False
        self.control.clear_emergency_stop()

        # 分步执行任务
        for index, (label, action) in enumerate(steps, start=1):
            self.state["mission"] = {
                "active": True,
                "step": label,
                "progress": round((index - 1) / total, 2),
            }
            self.state["control_state"] = f"任务执行中: {label}"
            self._append_log(f"任务步骤 {index}/{total}: {label}", "info")
            self.publish_state()
            await action()

        self.state["mission"] = {"active": False, "step": "任务完成", "progress": 1.0}
        self._append_log("任务完成: 起飞 1m -> 悬停 5s -> 前进 2m -> 悬停 5s -> 降落", "success")

    # 任务：起飞到1米
    async def _mission_takeoff(self, set_alitude=1.4):
        self.state["target_altitude"] = set_alitude
        await self.ensure_armed()
        await self.control.takeoff(set_alitude)

    # 任务：悬停5秒
    async def _mission_hover_one(self):
        await self.control.hover(5)

    # 任务：前进2米
    async def _mission_forward(self, set_forward=6.0):
        await self.control.forward(set_forward)

    # 任务：悬停5秒
    async def _mission_hover_two(self):
        await self.control.hover(5)

    # 执行单条指令（核心调度函数）
    async def execute_command(self, payload):
        command = str(payload.get("command", "")).strip()
        request_id = payload.get("request_id")
        requested_at = payload.get("requested_at")

        # 设置高度单独处理，不占用忙碌状态
        if command == "set_target_altitude":
            await self.handle_set_target_altitude(payload)
            return

        # 紧急状态下只允许解锁和紧急指令
        if self.state["emergency"] and command not in {"arm", "emergency"}:
            message = "当前处于紧急停桨状态，请先确认安全后重新解锁"
            self._append_log(message, "warning")
            self._set_last_command(command, "error", message, request_id, requested_at)
            self.publish_state()
            return

        # 标记忙碌，开始执行
        label = self._command_label(command)
        self.state["busy"] = True
        self.state["control_state"] = f"{label}执行中"
        self._set_last_command(command, "running", f"{label}执行中", request_id, requested_at)
        self._append_log(f"收到控制指令: {label}", "info")
        self.publish_state()

        try:
            # 确保连接
            connected = await self.connect_drone()
            if not connected:
                raise RuntimeError("无人机未连接")

            # ===================== 指令分发 =====================
            if command == "arm":
                await self.ensure_armed()
                message = "无人机已解锁"
                self.state["control_state"] = "已解锁，等待起飞"

            elif command == "disarm":
                await self.control.disarm()
                message = "无人机已上锁"
                self.state["control_state"] = "已上锁"

            elif command == "takeoff":
                altitude = self._clamp(self._as_float(payload.get("altitude"), self.state["target_altitude"]), 0.5, 10.0)
                self.state["target_altitude"] = altitude
                await self.ensure_armed()
                await self.control.takeoff(altitude)
                message = f"起飞完成，当前目标高度 {altitude:.1f} m"
                self.state["control_state"] = "机体悬停待命"

            elif command == "forward":
                if not self.state["flying"] and self.state["altitude"] < 0.2:
                    raise RuntimeError("无人机尚未起飞，无法前进")
                distance = self._clamp(self._as_float(payload.get("distance"), 1.0), 0.1, 5.0)
                await self.control.forward(distance)
                message = f"前进 {distance:.1f} m 完成"
                self.state["control_state"] = "机体稳定悬停"

            elif command == "hover":
                if not self.state["flying"] and self.state["altitude"] < 0.2:
                    raise RuntimeError("无人机尚未起飞，无法悬停")
                seconds = self._clamp(self._as_float(payload.get("seconds"), 5.0), 1.0, 30.0)
                await self.control.hover(seconds)
                message = f"悬停 {seconds:.1f} 秒完成"
                self.state["control_state"] = "悬停完成"

            elif command == "land":
                await self.control.land()
                message = "无人机已降落"
                self.state["control_state"] = "已落地"

            elif command == "mission":
                await self.run_mission()
                message = "任务执行完成"
                self.state["control_state"] = "任务完成"

            else:
                raise ValueError(f"未知命令: {command}")
            # ======================================================

            self._append_log(message, "success")
            status = "success"

        # 捕获紧急停止异常
        except EmergencyStop:
            status = "interrupted"
            message = "动作已被紧急停桨中断"
            self.state["emergency"] = True
            self.state["mission"] = {"active": False, "step": "已中断", "progress": 0.0}
            self.state["control_state"] = "已紧急停桨"
            self._append_log(message, "error")

        # 其他异常
        except Exception as exc:
            status = "error"
            message = f"{label}失败: {exc}"
            # 连接异常则标记未连接
            if any(key in str(exc).lower() for key in ["unavailable", "connection", "grpc", "socket", "channel"]):
                self.control.connected = False
                self.state["connected"] = False
            self.state["control_state"] = message
            self.state["mission"] = {"active": False, "step": "待机", "progress": 0.0}
            self._append_log(message, "error")

        # 最终清理忙碌状态
        finally:
            self.state["busy"] = False
            if not (self.state["emergency"] and status == "interrupted"):
                self._set_last_command(command, status, message, request_id, requested_at)
            self.publish_state()

    # 指令工作协程：从队列取出并执行
    async def command_worker(self):
        while True:
            payload = await self.command_queue.get()
            try:
                await self.execute_command(payload)
            finally:
                self.command_queue.task_done()

    # 处理紧急停桨指令（最高优先级）
    async def handle_emergency(self, payload):
        request_id = payload.get("request_id")
        requested_at = payload.get("requested_at")

        # 清空队列、标记紧急状态
        self._drain_command_queue()
        self.state["busy"] = False
        self.state["emergency"] = True
        self.state["mission"] = {"active": False, "step": "紧急停桨", "progress": 0.0}
        self.state["control_state"] = "紧急停桨中"
        self._set_last_command("emergency", "running", "正在执行紧急停桨", request_id, requested_at)
        self._append_log("收到紧急停止指令，立即停桨", "error")
        self.publish_state()

        try:
            connected = await self.connect_drone()
            if not connected:
                raise RuntimeError("无人机未连接")

            # 执行底层紧急停止
            await self.control.emergency_stop()
            self.state["armed"] = False
            self.state["flying"] = False
            self.state["control_state"] = "已紧急停桨"
            message = "紧急停桨已执行，电机动力已切断"
            status = "success"
            self._append_log(message, "error")
        except Exception as exc:
            status = "error"
            message = f"紧急停桨失败: {exc}"
            self.state["control_state"] = message
            self._append_log(message, "error")
        finally:
            self.state["busy"] = False
            self._set_last_command("emergency", status, message, request_id, requested_at)
            self.publish_state()

    # 启动 MQTT 客户端
    def start_mqtt(self):
        self.mqtt_client.reconnect_delay_set(min_delay=1, max_delay=3)
        self.mqtt_client.connect(BROKER, BROKER_PORT, 60)
        self.mqtt_client.loop_start()

    # 服务主入口
    async def run(self):
        self.loop = asyncio.get_running_loop()
        self._append_log("启动无人机控制订阅服务", "info")
        self.start_mqtt()

        # 启动所有后台任务
        tasks = [
            asyncio.create_task(self.command_worker()),
            asyncio.create_task(self.publish_loop()),
            asyncio.create_task(self.environment_loop()),
            asyncio.create_task(self.connection_keeper()),
        ]

        await asyncio.gather(*tasks)


# 程序入口
async def main():
    service = DroneService()
    await service.run()


if __name__ == "__main__":
    asyncio.run(main())