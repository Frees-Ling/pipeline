import numpy as np
import pandas as pd

# ================= 参数 =================
dt = 0.02
takeoff_height = 1.0
forward_distance = 2.0
forward_vmax = 0.5
hover_time = 5.0

mode_takeoff = 10
mode_hover = 20
mode_forward = 30
mode_land = 100

# ================= 工具函数：五次多项式（超关键） =================
def min_jerk(t, T, p0, p1):
    tau = t / T
    return p0 + (p1 - p0) * (10*tau**3 - 15*tau**4 + 6*tau**5)

# ================= 起飞 =================
T_takeoff = 3.0   # 🔥 比你原来慢一点 → 更稳
t_takeoff = np.arange(0, T_takeoff, dt)

pz_takeoff = min_jerk(t_takeoff, T_takeoff, 0, takeoff_height)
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

# ================= 悬停 =================
t_hover = np.arange(0, hover_time, dt)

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

# ================= 前进 =================
T_forward = 6.0
t_forward = np.arange(0, T_forward, dt)

px_forward = min_jerk(t_forward, T_forward, 0, forward_distance)
vx_forward = np.gradient(px_forward, dt)
ax_forward = np.gradient(vx_forward, dt)

# ✅ 限速（防炸）
vx_forward = np.clip(vx_forward, -forward_vmax, forward_vmax)
ax_forward = np.clip(ax_forward, -1.0, 1.0)

# ✅ 高度补偿（核心）
k_comp = 0.3
pz_forward = takeoff_height + k_comp * vx_forward**2

py_forward = np.zeros_like(px_forward)
vy_forward = np.zeros_like(px_forward)
ay_forward = np.zeros_like(px_forward)

vz_forward = np.gradient(pz_forward, dt)
az_forward = np.gradient(vz_forward, dt)

yaw_forward = np.zeros_like(px_forward)
mode_forward_array = np.full_like(px_forward, mode_forward)

# ================= 前进后悬停（关键补丁） =================
t_stop = np.arange(0, 2.0, dt)

px_stop = np.full_like(t_stop, px_forward[-1])
py_stop = np.zeros_like(t_stop)
pz_stop = np.full_like(t_stop, pz_forward[-1])  # 用当前高度

vx_stop = np.zeros_like(t_stop)
vy_stop = np.zeros_like(t_stop)
vz_stop = np.zeros_like(t_stop)

ax_stop = np.zeros_like(t_stop)
ay_stop = np.zeros_like(t_stop)
az_stop = np.zeros_like(t_stop)

yaw_stop = np.zeros_like(t_stop)
mode_stop_array = np.full_like(t_stop, mode_hover)
# ================= 降落 =================
T_land = 3.0
t_land = np.arange(0, T_land, dt)

pz_land = min_jerk(t_land, T_land, takeoff_height, 0)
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

# ================= 拼接 =================
t_hover_shifted = t_hover + t_takeoff[-1]
t_forward_shifted = t_forward + t_hover_shifted[-1]
t_stop_shifted = t_stop + t_forward_shifted[-1]
t_land_shifted = t_land + t_stop_shifted[-1]

t_total = np.concatenate([
    t_takeoff,
    t_hover_shifted,
    t_forward_shifted,
    t_stop_shifted,   # 👈 新加
    t_land_shifted
])

px_total = np.concatenate([
    px_takeoff, px_hover, px_forward, px_stop, px_land
])
py_total = np.concatenate([
    py_takeoff, py_hover, py_forward, py_stop, py_land
])
pz_total = np.concatenate([
    pz_takeoff, pz_hover, pz_forward, pz_stop, pz_land
])

# 时间
t_total = np.concatenate([
    t_takeoff,
    t_hover_shifted,
    t_forward_shifted,
    t_stop_shifted,
    t_land_shifted
])

# 位置
px_total = np.concatenate([px_takeoff, px_hover, px_forward, px_stop, px_land])
py_total = np.concatenate([py_takeoff, py_hover, py_forward, py_stop, py_land])
pz_total = np.concatenate([pz_takeoff, pz_hover, pz_forward, pz_stop, pz_land])

# 速度（⚠️最容易漏）
vx_total = np.concatenate([vx_takeoff, vx_hover, vx_forward, vx_stop, vx_land])
vy_total = np.concatenate([vy_takeoff, vy_hover, vy_forward, vy_stop, vy_land])
vz_total = np.concatenate([vz_takeoff, vz_hover, vz_forward, vz_stop, vz_land])

# 加速度
ax_total = np.concatenate([ax_takeoff, ax_hover, ax_forward, ax_stop, ax_land])
ay_total = np.concatenate([ay_takeoff, ay_hover, ay_forward, ay_stop, ay_land])
az_total = np.concatenate([az_takeoff, az_hover, az_forward, az_stop, az_land])

# yaw
yaw_total = np.concatenate([yaw_takeoff, yaw_hover, yaw_forward, yaw_stop, yaw_land])

# mode
mode_total = np.concatenate([
    mode_takeoff_array,
    mode_hover_array,
    mode_forward_array,
    mode_stop_array,
    mode_land_array
])

# ================= 输出 =================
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

df.to_csv("smooth_pipeline_mission_v2.csv", index=False)
print("✅ smooth_pipeline_mission_v2.csv 已生成")