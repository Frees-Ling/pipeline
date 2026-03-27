import asyncio
import csv
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityNedYaw


# =========================
# PID 控制器
# =========================
class PID:
    def __init__(self, kp, ki, kd, limit=2.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit

        self.integral = 0.0
        self.last_error = 0.0

    def update(self, error, dt):

        self.integral += error * dt

        derivative = (error - self.last_error) / dt if dt > 0 else 0.0
        self.last_error = error

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        if output > self.limit:
            output = self.limit

        if output < -self.limit:
            output = -self.limit

        return output


# =========================
# 读取CSV轨迹
# =========================
def load_trajectory(csv_file):

    traj = []

    with open(csv_file) as f:

        reader = csv.DictReader(f)

        for row in reader:

            traj.append({

                "t": float(row["t"]),

                "vx": float(row["vx"]),
                "vy": float(row["vy"]),
                "vz": float(row["vz"]),

                "yaw": float(row["yaw"])

            })

    return traj


# =========================
# 光流速度监听
# =========================
class OpticalFlowVelocity:

    def __init__(self):

        self.vel_n = 0.0
        self.vel_e = 0.0

    async def start(self, drone):

        async for odom in drone.telemetry.odometry():

            self.vel_n = odom.velocity_body.x_m_s
            self.vel_e = odom.velocity_body.y_m_s


# =========================
# 主程序
# =========================
async def run():

    print("连接飞控...")

    drone = System()

    await drone.connect(system_address="serial:///dev/cu.usbserial-110:115200")

    async for state in drone.core.connection_state():

        if state.is_connected:

            print("飞控连接成功")

            break


    # 读取轨迹
    traj = load_trajectory("trajectory.csv")

    print("轨迹点数量:", len(traj))


    # 光流监听
    flow = OpticalFlowVelocity()

    asyncio.create_task(flow.start(drone))


    # PID 控制器
    pid_vx = PID(0.6, 0.05, 0.02)
    pid_vy = PID(0.6, 0.05, 0.02)


    # 初始化 Offboard
    print("初始化Offboard")

    for _ in range(20):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0, 0)
        )

        await asyncio.sleep(0.05)


    print("解锁")

    await drone.action.arm()


    # ARM后再发送setpoint
    for _ in range(10):

        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(0, 0, 0, 0)
        )

        await asyncio.sleep(0.05)


    try:

        await drone.offboard.start()

        print("Offboard启动成功")

    except OffboardError as e:

        print("Offboard启动失败:", e)

        return


    print("开始轨迹跟踪")

    last_time = traj[0]["t"]


    for point in traj:

        current_time = point["t"]

        dt = current_time - last_time

        if dt <= 0:
            dt = 0.02

        last_time = current_time


        # CSV 前馈速度
        ff_vx = point["vx"]
        ff_vy = point["vy"]
        ff_vz = point["vz"]

        yaw = point["yaw"]


        # 当前光流速度
        vel_n = flow.vel_n
        vel_e = flow.vel_e


        # 速度误差
        err_vx = ff_vx - vel_n
        err_vy = ff_vy - vel_e


        # PID 修正
        corr_vx = pid_vx.update(err_vx, dt)
        corr_vy = pid_vy.update(err_vy, dt)


        # 最终速度
        vx = ff_vx + corr_vx
        vy = ff_vy + corr_vy
        vz = ff_vz


        # 发送控制
        await drone.offboard.set_velocity_ned(
            VelocityNedYaw(vx, vy, vz, yaw)
        )


        await asyncio.sleep(dt)


    print("轨迹完成")


    await drone.offboard.set_velocity_ned(
        VelocityNedYaw(0, 0, 0, 0)
    )

    await asyncio.sleep(1)


    print("降落")

    await drone.action.land()

    await asyncio.sleep(10)


# =========================
# 入口
# =========================
if __name__ == "__main__":

    asyncio.run(run())