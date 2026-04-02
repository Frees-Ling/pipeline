#!/usr/bin/env bash

echo "🚀 启动 ROS 系统..."

# 1️⃣ 启动 roscore
gnome-terminal -- bash -c "
echo '🧠 启动 roscore...';
roscore;
exec bash
"

# 等待 roscore 完全启动（很关键）
sleep 3

# 2️⃣ 启动你的节点
gnome-terminal -- bash -c "
echo '📦 加载环境...';
source ~/your_workspace/devel/setup.bash;

echo '🎥 启动视频服务节点...';
rosrun pipeline vedio_serive.py;

exec bash
"

echo "✅ 所有进程已启动"
# chmod +x start.sh