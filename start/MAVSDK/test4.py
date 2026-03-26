import asyncio
import csv
import io
import os
import time
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityNedYaw


# =============================
# PID 控制器
# =============================

class PIDController:

    def __init__(self, kp, ki, kd, limit=2.0):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0
        self.prev_error = 0

        self.limit = limit

    def update(self, error, dt):

        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.prev_error = error

        output = max(min(output, self.limit), -self.limit)

        return output


# =============================
# 读取 CSV 轨迹（第一段代码的方式）
# =============================

def load_trajectory(csv_path):

    traj = []

    with open(csv_path, "r", encoding="utf-8") as f:
        content = f.read()

    reader = csv.DictReader(io.StringIO(content))

    for row in reader:

        t = float(row["t"])

        px = float(row["px"])
        py = float(row["py"])
        pz = float(row["pz"])

        vx = float(row["vx"])
        vy = float(row["vy"])
        vz = float(row["vz"])

        yaw = float(row["yaw"])

        mode = int(row["mode"])

        # ENU -> NED
        z = -pz
        vz = -vz

        traj.append({
            "t": t,
            "x": px,
            "y": py,
            "z": z,
            "vx": vx,
            "vy": vy,
            "vz": vz,
            "yaw": yaw,
            "mode": mode
        })

    return traj


# =============================
# 找当前参考点
# =============================

def get_reference(traj, t):

    for i in range(len(traj) - 1):

        if traj[i]["t"] <= t < traj[i + 1]["t"]:
            return traj[i]

    return traj[-1]


# =============================
# 主控制函数
# =============================

async def run():

    # =============================
    # 连接 PX4
    # =============================

    drone = System()
    await drone.connect(system_address="serial:///dev/cu.usbserial-110:115200")

    print("等待连接...")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("无人机已连接")
            break

    print("等待定位...")

    async for health in drone.telemetry.health():
        if health.is_global_position_ok:
            print("定位 OK")
            break

    # =============================
    # 读取轨迹文件
    # =============================

    BASE_DIR = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(BASE_DIR, "simple_mission_v2.csv")

    traj = load_trajectory(csv_path)

    print("轨迹点数量:", len(traj))

    # =============================
    # PID 控制器
    # =============================

    pid_x = PIDController(0.8, 0.0, 0.2)
    pid_y = PIDController(0.8, 0.0, 0.2)
    pid_z = PIDController(1.0, 0.0, 0.3)

    # =============================
    # 解锁 + 起飞
    # =============================

    print("解锁")
    await drone.action.arm()

    print("起飞")
    await drone.action.takeoff()

    await asyncio.sleep(5)

    # =============================
    # 启动 Offboard
    # =============================

    print("启动 Offboard")

    await drone.offboard.set_velocity_ned(
        VelocityNedYaw(0, 0, 0, 0)
    )

    try:
        await drone.offboard.start()

    except OffboardError as error:

        print("Offboard 启动失败:", error)
        await drone.action.disarm()
        return

    # =============================
    # 当前状态
    # =============================

    current_pos = {"x": 0, "y": 0, "z": 0}

    async def position_listener():
        async for pos in drone.telemetry.position_velocity_ned():

            current_pos["x"] = pos.position.north_m
            current_pos["y"] = pos.position.east_m
            current_pos["z"] = pos.position.down_m

    asyncio.create_task(position_listener())

    # =============================
    # 控制循环
    # =============================

    print("开始轨迹")

    start_time = time.time()
    last_time = start_time

    while True:

        now = time.time()
        t = now - start_time
        dt = now - last_time

        last_time = now

        ref = get_reference(traj, t)

        x_ref = ref["x"]
        y_ref = ref["y"]
        z_ref = ref["z"]

        vx_ref = ref["vx"]
        vy_ref = ref["vy"]
        vz_ref = ref["vz"]

        yaw_ref = ref["yaw"]

        # =============================
        # 误差
        # =============================

        ex = x_ref - current_pos["x"]
        ey = y_ref - current_pos["y"]
        ez = z_ref - current_pos["z"]

        # =============================
        # PID + 前馈
        # =============================

        vx_cmd = vx_ref + pid_x.update(ex, dt)
        vy_cmd = vy_ref + pid_y.update(ey, dt)
        vz_cmd = vz_ref + pid_z.update(ez, dt)

        # =============================
        # 发送控制
        # =============================

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(
                vx_cmd,
                vy_cmd,
                vz_cmd,
                yaw_ref
            )
        )

        # =============================
        # 安全保护
        # =============================

        if abs(current_pos["x"]) > 10 or abs(current_pos["y"]) > 10:

            print("超出安全范围，停止")
            break

        # =============================
        # 结束轨迹
        # =============================

        if t > traj[-1]["t"]:
            print("轨迹完成")
            break

        await asyncio.sleep(0.05)

    # =============================
    # 停止 Offboard
    # =============================

    print("停止 Offboard")

    try:
        await drone.offboard.stop()
    except:
        pass

    # =============================
    # 降落
    # =============================

    print("降落")

    await drone.action.land()

    await asyncio.sleep(10)

    print("完成")


# =============================
# 程序入口
# =============================

if __name__ == "__main__":

    asyncio.run(run())