# DroneHound 无人机控制系统

基于Flask + MQTT + MAVSDK + SocketIO的无人机远程控制系统，支持实时状态回传和详细日志输出。

## 功能特性

- 🖥️ **Web界面控制**: 现代化的响应式前端，支持所有无人机操作
- 📡 **MQTT通信**: 可靠的消息队列通信架构
- 🔄 **实时状态同步**: WebSocket实时回传无人机状态和高度
- 📊 **详细日志**: 前后端双重日志输出，操作反馈清晰
- ⚡ **异步处理**: 基于asyncio的异步无人机控制
- 🛡️ **错误处理**: 完善的异常处理和用户友好的错误提示
- 🔧 **跨平台支持**: Windows、macOS、Ubuntu完整支持

## 系统架构

```
前端 (HTML/CSS/JS + SocketIO)
    ↓ HTTP/WebSocket
Flask应用 (REST API + SocketIO服务器)
    ↓ MQTT
MQTT Broker (Mosquitto)
    ↓ MQTT
无人机订阅者 (MAVSDK控制)
    ↓ 串口
无人机硬件 (PX4/ArduPilot)
```

## 技术栈

- **后端**: Python 3.8+, Flask, Flask-SocketIO, Paho-MQTT
- **前端**: HTML5, CSS3, JavaScript (ES6+), SocketIO客户端
- **通信**: MQTT (Mosquitto), WebSocket
- **无人机**: MAVSDK, PX4/ArduPilot固件
- **部署**: 跨平台 (Windows/macOS/Linux)

## 安装依赖

### 1. Python环境

确保Python 3.8+已安装。

```bash
# 检查Python版本
python --version
# 或
python3 --version
```

### 2. 安装Python包

```bash
pip install flask flask-socketio python-socketio paho-mqtt mavsdk flask-cors
```

### 3. 安装MQTT Broker

#### macOS (使用Homebrew)

```bash
brew install mosquitto
brew services start mosquitto

# Windows
[mosquitto](https://mosquitto.org/download/)

# Linux
snap install mosquitto
```

#### Ubuntu/Debian

```bash
sudo apt update
sudo apt install mosquitto mosquitto-clients
sudo systemctl start mosquitto
sudo systemctl enable mosquitto
```

#### Windows

1. 下载Mosquitto: <https://mosquitto.org/download/>
2. 解压到 `C:\mosquitto\`
3. 安装服务:

   ```cmd
   mosquitto.exe -c mosquitto.conf -d
   ```

4. 或添加到系统服务

### 4. 验证安装

```bash
# 检查Mosquitto
mosquitto -h

# 检查Python包
python -c "import flask, paho.mqtt, mavsdk; print('All packages installed')"
```

## 配置

### 串口配置

修改 `subscribe.py` 中的串口路径:

```python
control = MainControl(port="/dev/cu.usbserial-130", baudrate="115200")  # macOS
# 或 Windows
control = MainControl(port="COM3", baudrate="115200")
# 或 Linux
control = MainControl(port="/dev/ttyUSB0", baudrate="115200")
```

### 网络配置

默认配置:

- Flask端口: 5050
- MQTT Broker: localhost:1883
- MQTT Topics: drone/control, drone/status

如需修改，在 `app.py` 和 `subscribe.py` 中更改。

## 运行步骤

### 1. 启动MQTT Broker

#### macOS/Ubuntu

```bash
# 检查状态
brew services list | grep mosquitto  # macOS
sudo systemctl status mosquitto      # Ubuntu

# 启动
brew services start mosquitto        # macOS
sudo systemctl start mosquitto       # Ubuntu
```

#### Windows

```cmd
# 以管理员身份运行命令提示符
net start mosquitto
```

### 2. 启动Flask后端

```bash
cd start/MQTT
python app.py
```

成功启动显示:

```
✅ Flask MQTT连接成功
 * Running on http://0.0.0.0:5050/
```

### 3. 启动无人机订阅者

新开终端:

```bash
cd start/MQTT
python subscribe.py
```

成功启动显示:

```
✅ 已连接 MQTT
🚀 启动无人机控制系统
```

### 4. 打开浏览器

访问: `http://localhost:5050`

## 使用指南

### 基本操作流程

1. **连接无人机**: 确保无人机上电，串口连接正确
2. **解锁电机**: 点击"解锁"按钮
3. **设置起飞高度**: 输入期望高度 (0.5-10m)
4. **起飞**: 点击"起飞"按钮
5. **执行任务**: 前进、悬停等操作
6. **降落**: 点击"降落"按钮
7. **上锁**: 点击"执行任务"按钮

### 界面说明

- **控制面板**: 主要操作按钮
- **实时命令输出**: 显示当前状态和最后操作
- **环境&本体**: 显示高度、速度等传感器数据
- **气体检测**: 模拟气体传感器数据
- **紧急停止**: 立即降落并停止所有操作

### 日志查看

- **前端日志**: 浏览器控制台 (F12)
- **后端日志**: Flask终端
- **无人机日志**: subscribe.py终端
- **MQTT日志**: Mosquitto日志

## API接口

### REST API

- `GET /`: 主页面
- `POST /cmd/<command>`: 发送控制命令

支持命令:

- `arm`: 解锁电机
- `disarm`: 上锁电机
- `takeoff`: 起飞 (需altitude参数)
- `land`: 降落
- `forward`: 前进 (需distance参数)
- `hover`: 悬停 (可选seconds参数)
- `emergency`: 紧急停止

请求示例:

```bash
curl -X POST http://localhost:5050/cmd/takeoff \
  -H "Content-Type: application/json" \
  -d '{"altitude": 2.0}'
```

### WebSocket事件

- `status_update`: 实时状态更新

  ```json
  {
    "armed": true,
    "flying": false,
    "altitude": 2.5,
    "message": "已起飞至2.5m"
  }
  ```

## 故障排除

### 常见问题

#### 1. HTTP 400 Bad Request

- 检查Flask是否正常启动
- 确认MQTT Broker运行
- 查看Flask终端错误日志

#### 2. 串口连接失败

- 检查串口路径和权限
- Windows: 使用设备管理器查找COM端口
- macOS/Linux: `ls /dev/tty*` 或 `ls /dev/cu*`

#### 3. MQTT连接失败

```bash
# 检查Mosquitto状态
ps aux | grep mosquitto

# 测试MQTT连接
mosquitto_pub -h localhost -t test -m "hello"
```

#### 4. 前端无法连接

- 检查Flask端口5050是否被占用
- 确认防火墙设置
- 查看浏览器控制台错误

#### 5. 无人机无响应

- 确认MAVSDK兼容的固件 (PX4/ArduPilot)
- 检查波特率设置
- 查看subscribe.py日志

### 日志分析

#### Flask日志

```
✅ Flask MQTT连接成功  # MQTT连接正常
 * Running on http://0.0.0.0:5050/  # Flask启动成功
```

#### Subscribe日志

```
✅ 已连接 MQTT          # MQTT订阅成功
🔄 开始执行指令: takeoff # 收到命令
🚁 执行起飞，高度: 2.0m  # 开始执行
✅ 起飞成功             # 执行成功
```

#### 前端日志

```
[✓] 指令 "takeoff" 已发送至 MQTT  # 发送成功
Connected to server                # WebSocket连接成功
Status update: {altitude: 2.0}     # 状态更新
```

## 开发说明

### 项目结构

```
start/MQTT/
├── app.py              # Flask后端
├── subscribe.py        # 无人机控制订阅者
├── templates/
│   └── index.html      # 前端界面
├── ways/
│   ├── __init__.py
│   └── tool.py         # 无人机控制类
├── README.md           # 文档
└── doc/
    └── api_example.py  # API示例
```

### 扩展开发

#### 添加新命令

1. 在 `subscribe.py` 的 `handle_command` 中添加处理逻辑
2. 在前端 `CONFIG.COMMANDS` 中添加命令定义
3. 在HTML中添加按钮和事件绑定

#### 自定义状态回传

修改 `publish_status` 调用，添加更多状态字段。

#### 传感器集成

在 `tool.py` 中添加传感器读取方法，通过MQTT发布。

## 许可证

本项目仅用于教育和研究目的。请遵守当地法律法规使用无人机。

## 贡献

欢迎提交Issue和Pull Request。
