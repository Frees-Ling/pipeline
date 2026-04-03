# DroneHound 无人机控制系统

基于Flask + MQTT + MAVSDK的无人机远程控制系统。

## 功能特性

- 前端Web界面控制无人机
- MQTT消息队列通信
- 实时日志输出
- 支持起飞、降落、前进、悬停等操作
- 错误处理和详细日志

## 系统架构

- **前端**: HTML/CSS/JavaScript (Flask模板)
- **后端**: Flask应用，处理HTTP请求，转发到MQTT
- **通信**: MQTT Broker (Mosquitto)
- **无人机控制**: MAVSDK + 串口通信

## 安装依赖

```bash
# 安装Python依赖
pip install flask paho-mqtt mavsdk

# 安装MQTT Broker
brew install mosquitto
brew services start mosquitto

# Windows
[mosquitto](https://mosquitto.org/download/)

# Linux
snap install mosquitto
```

## 运行步骤

1. **启动MQTT Broker**:

   ```bash
   brew services start mosquitto
   ```

2. **启动Flask后端**:

   ```bash
   cd start/MQTT
   python app.py
   ```

3. **启动无人机订阅者** (新终端):

   ```bash
   cd start/MQTT
   python subscribe.py
   ```

4. **打开浏览器**:
   访问 `http://localhost:5050`

## API接口

- `GET/POST /`: 主页面
- `GET/POST /cmd/<command>`: 发送控制命令
  - 支持命令: arm, disarm, takeoff, land, forward, hover, emergency
  - POST支持额外参数，如高度、距离

## 日志输出

- 后端终端显示详细操作日志
- 前端显示网络状态和最后请求/响应

## 注意事项

- 确保无人机串口连接正确 (默认 `/dev/cu.usbserial-130`)
- MQTT Broker运行在localhost:1883
- Flask运行在localhost:5050

## 故障排除

- 如果连接失败，检查串口路径和波特率
- 确保mosquitto服务正在运行
- 查看终端日志获取详细错误信息
