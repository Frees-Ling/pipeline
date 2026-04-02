# MQTT START
```bash
sudo apt update
sudo apt install mosquitto mosquitto-clients

pip install flask paho-mqtt
pip install flask-socketio
```
```
浏览器（网页）
  ├── 控制按钮（起飞/前进）
  ├── 状态显示（高度、电量）
  └── 视频画面（摄像头）

        ↓

Flask服务器（中间层）
  ├── HTTP：接收按钮点击
  ├── MQTT：发控制命令
  └── WebSocket：推送状态

        ↓

MQTT服务器（本地）
        ↓
无人机控制程序（MAVSDK）
        ↑
摄像头视频（OpenCV）
```