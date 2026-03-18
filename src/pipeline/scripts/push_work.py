#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import asyncio
import websockets
import threading

bridge = CvBridge()
latest_frame = None
lock = threading.Lock()

# ROS回调
def image_callback(msg):
    global latest_frame
    try:
        frame = bridge.imgmsg_to_cv2(msg, "bgr8")
        with lock:
            latest_frame = frame
    except Exception as e:
        rospy.logerr(f"图像转换失败: {e}")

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
            _, buffer = cv2.imencode(
                '.jpg',
                frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), 60]  # 压缩
            )
            await websocket.send(buffer.tobytes())

        await asyncio.sleep(0.03)  # 30FPS

def main():
    rospy.init_node("ws_stream_node")

    rospy.Subscriber("/camera/image_raw", Image, image_callback)

    # WebSocket服务
    start_server = websockets.serve(stream, "0.0.0.0", 8765)

    loop = asyncio.get_event_loop()
    loop.run_until_complete(start_server)

    rospy.loginfo("🚀 推流启动 ws://开发板IP:8765")

    loop.run_forever()

if __name__ == "__main__":
    main()