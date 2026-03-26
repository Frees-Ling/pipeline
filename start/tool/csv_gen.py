import numpy as np
import pandas as pd
from scipy.interpolate import CubicSpline

# ================= 参数设置 =================
dt = 0.02  # 时间步长
takeoff_height = 1.0  # 起飞高度 m
forward_distance = 2.0  # 前进距离 m
forward_vmax = 0.5  # 前进最大速度 m/s
hover_time = 5.0  # 悬停时间 s
mode_takeoff = 10
mode_hover = 20
mode_forward = 30
mode_land = 100

# ================= 起飞阶段 =================
t_takeoff = np.arange(0, 2 + dt, dt)
pz_takeoff = CubicSpline([0, 2], [0, takeoff_height])(t_takeoff)
vz_takeoff = np.gradient(pz_takeoff, dt)
az_takeoff = np.gradient(vz_takeoff, dt)
px_takeoff = np.zeros_like(t_takeoff)
py_takeoff = np.zeros_like(t_takeoff)
vx_takeoff = np.zeros_like(t_takeoff)
vy_takeoff = np.zeros_like(t_takeoff)
ax_takeoff = np.zeros_like(t_takeoff)
ay_takeoff = np.zeros_like(t_takeoff)
yaw_takeoff = np.zeros_like(t_takeoff)
mode_takeoff_array = np.full_like(t_takeoff, mode_takeoff)

# ================= 悬停阶段 =================
t_hover = np.arange(0, hover_time + dt, dt)
px_hover = np.full_like(t_hover, px_takeoff[-1])
py_hover = np.zeros_like(t_hover)
pz_hover = np.full_like(t_hover, takeoff_height)
vx_hover = np.zeros_like(t_hover)
vy_hover = np.zeros_like(t_hover)
vz_hover = np.zeros_like(t_hover)
ax_hover = np.zeros_like(t_hover)
ay_hover = np.zeros_like(t_hover)
az_hover = np.zeros_like(t_hover)
yaw_hover = np.zeros_like(t_hover)
mode_hover_array = np.full_like(t_hover, mode_hover)

# ================= 前进阶段 =================
t_forward_total = 20.0
t_forward = np.arange(0, t_forward_total + dt, dt)
# 三段加减速
t_acc = t_forward_total * 0.2
t_dec = t_forward_total * 0.2
t_const = t_forward_total - t_acc - t_dec
t_points = [0, t_acc, t_acc + t_const, t_forward_total]
x_points = [0, forward_vmax*t_acc/2, forward_vmax*(t_acc+t_const), forward_distance]
cs_px = CubicSpline(t_points, x_points)
cs_vx = cs_px.derivative()
cs_ax = cs_vx.derivative()
px_forward = cs_px(t_forward)
vx_forward = cs_vx(t_forward)
ax_forward = cs_ax(t_forward)
py_forward = np.zeros_like(px_forward)
vy_forward = np.zeros_like(px_forward)
ay_forward = np.zeros_like(px_forward)
pz_forward = np.full_like(px_forward, takeoff_height)
vz_forward = np.zeros_like(px_forward)
az_forward = np.zeros_like(px_forward)
yaw_forward = np.zeros_like(px_forward)
mode_forward_array = np.full_like(px_forward, mode_forward)

# ================= 降落阶段 =================
t_land = np.arange(0, 2 + dt, dt)
pz_land = CubicSpline([0, 2], [takeoff_height, 0])(t_land)
vz_land = np.gradient(pz_land, dt)
az_land = np.gradient(vz_land, dt)
px_land = np.full_like(t_land, px_forward[-1])
py_land = np.zeros_like(t_land)
vx_land = np.zeros_like(t_land)
vy_land = np.zeros_like(t_land)
ax_land = np.zeros_like(t_land)
ay_land = np.zeros_like(t_land)
yaw_land = np.zeros_like(t_land)
mode_land_array = np.full_like(t_land, mode_land)

# ================= 时间偏移 =================
t_hover_shifted = t_hover + t_takeoff[-1]
t_forward_shifted = t_forward + t_hover_shifted[-1]
t_land_shifted = t_land + t_forward_shifted[-1]

# ================= 合并 =================
t_total = np.concatenate([t_takeoff, t_hover_shifted, t_forward_shifted, t_land_shifted])
px_total = np.concatenate([px_takeoff, px_hover, px_forward, px_land])
py_total = np.concatenate([py_takeoff, py_hover, py_forward, py_land])
pz_total = np.concatenate([pz_takeoff, pz_hover, pz_forward, pz_land])
vx_total = np.concatenate([vx_takeoff, vx_hover, vx_forward, vx_land])
vy_total = np.concatenate([vy_takeoff, vy_hover, vy_forward, vy_land])
vz_total = np.concatenate([vz_takeoff, vz_hover, vz_forward, vz_land])
ax_total = np.concatenate([ax_takeoff, ax_hover, ax_forward, ax_land])
ay_total = np.concatenate([ay_takeoff, ay_hover, ay_forward, ay_land])
az_total = np.concatenate([az_takeoff, az_hover, az_forward, az_land])
yaw_total = np.concatenate([yaw_takeoff, yaw_hover, yaw_forward, yaw_land])
mode_total = np.concatenate([mode_takeoff_array, mode_hover_array, mode_forward_array, mode_land_array])

# ================= 输出 CSV =================
df = pd.DataFrame({
    "idx": np.arange(len(t_total)),
    "t": t_total,
    "px": px_total,
    "py": py_total,
    "pz": pz_total,
    "vx": vx_total,
    "vy": vy_total,
    "vz": vz_total,
    "ax": ax_total,
    "ay": ay_total,
    "az": az_total,
    "yaw": yaw_total,
    "mode": mode_total.astype(int)
})

df.to_csv("smooth_pipeline_mission.csv", index=False)
print("✅ smooth_pipeline_mission.csv 已生成")