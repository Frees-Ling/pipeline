import asyncio
import websockets
import numpy as np
import cv2
import threading
from flask import Flask, Response

app = Flask(__name__)

latest_frame = None
lock = threading.Lock()

# ===============================
# WebSocket接收线程
# ===============================
async def receive_ws():
    global latest_frame

    uri = "ws://192.168.2.27:8765"  # ⚠️ 改成开发板IP

    async with websockets.connect(uri) as websocket:
        print("已连接开发板")

        while True:
            data = await websocket.recv()

            np_arr = np.frombuffer(data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            with lock:
                latest_frame = frame


def ws_thread():
    asyncio.new_event_loop().run_until_complete(receive_ws())


# ===============================
# Flask视频流（MJPEG）
# ===============================
def generate():
    global latest_frame

    while True:
        frame = None

        with lock:
            if latest_frame is not None:
                frame = latest_frame.copy()

        if frame is not None:
            _, buffer = cv2.imencode('.jpg', frame)
            jpg = buffer.tobytes()

            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')


@app.route('/')
def video():
    return Response(generate(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')


# ===============================
# 主函数
# ===============================
if __name__ == "__main__":
    # 启动WebSocket接收
    t = threading.Thread(target=ws_thread)
    t.daemon = True
    t.start()

    # 启动Flask
    print("打开浏览器：http://本机IP:5000")
    app.run(host="0.0.0.0", port=5050, threaded=True)