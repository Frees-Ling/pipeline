import asyncio
import websockets
import numpy as np
import cv2

async def receive():
    uri = "ws://192.168.2.27:8765"

    async with websockets.connect(uri) as websocket:
        while True:
            data = await websocket.recv()

            # 转成图像
            np_arr = np.frombuffer(data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            cv2.imshow("Video", frame)
            cv2.waitKey(1)

asyncio.run(receive())