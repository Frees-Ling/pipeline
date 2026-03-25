#!/usr/bin/env python3
import rospy
import cv2
import asyncio
import websockets
import threading
from http.server import SimpleHTTPRequestHandler, HTTPServer

latest_frame = None
lock = threading.Lock()

# 摄像头线程
def camera_thread():
    global latest_frame

    cap = cv2.VideoCapture(9)  # ⚠️ 改成你的设备

    if not cap.isOpened():
        rospy.logerr("摄像头打开失败")
        return

    rospy.loginfo("摄像头启动成功")

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret:
            continue

        with lock:
            latest_frame = frame


# WebSocket推流
async def stream(websocket, path):
    global latest_frame

    rospy.loginfo("客户端已连接")

    while True:
        frame = None
        with lock:
            if latest_frame is not None:
                frame = latest_frame.copy()

        if frame is not None:
            _, buffer = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
            await websocket.send(buffer.tobytes())

        await asyncio.sleep(0.03)


# HTTP服务器（提供网页）
def start_http():
    server = HTTPServer(("0.0.0.0", 8000), SimpleHTTPRequestHandler)
    print("🌐 网页访问：http://开发板IP:8000")
    server.serve_forever()


def main():
    rospy.init_node("ws_stream_node")

    # 摄像头线程
    t = threading.Thread(target=camera_thread)
    t.daemon = True
    t.start()

    # HTTP线程
    http_thread = threading.Thread(target=start_http)
    http_thread.daemon = True
    http_thread.start()

    # WebSocket
    start_server = websockets.serve(stream, "0.0.0.0", 8765)

    loop = asyncio.get_event_loop()
    loop.run_until_complete(start_server)

    rospy.loginfo("🚀 推流启动 ws://开发板IP:8765")

    loop.run_forever()


if __name__ == "__main__":
    main()