#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped
from cv_bridge import CvBridge
import cv2
import numpy as np

bridge = CvBridge()

# 控制发布器
vel_pub = rospy.Publisher('/mavros/setpoint_velocity/cmd_vel', TwistStamped, queue_size=10)

# 控制参数（你可以现场调）
Kp_x = 0.002   # 左右
Kp_y = 0.002   # 前后

def callback(msg):
    frame = bridge.imgmsg_to_cv2(msg, "bgr8")
    h, w, _ = frame.shape

    # 图像中心
    cx = w // 2
    cy = h // 2

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # 红色范围
    lower = np.array([0, 120, 70])
    upper = np.array([10, 255, 255])
    mask = cv2.inRange(hsv, lower, upper)

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    twist = TwistStamped()

    if cnts:
        c = max(cnts, key=cv2.contourArea)

        if cv2.contourArea(c) > 500:
            x, y, w_box, h_box = cv2.boundingRect(c)

            # 目标中心
            target_x = x + w_box // 2
            target_y = y + h_box // 2

            # 误差
            error_x = target_x - cx
            error_y = target_y - cy

            # 控制输出（关键🔥）
            twist.twist.linear.y = -Kp_x * error_x   # 左右
            twist.twist.linear.x = -Kp_y * error_y   # 前后

            # 画框
            cv2.rectangle(frame, (x,y), (x+w_box,y+h_box), (0,255,0), 2)
            cv2.circle(frame, (target_x, target_y), 5, (0,0,255), -1)

            print(f"误差: x={error_x}, y={error_y}")

    # 发布控制
    vel_pub.publish(twist)

    cv2.imshow("Tracking", frame)
    cv2.waitKey(1)


rospy.init_node("tracking_control")

rospy.Subscriber("/camera/image_raw", Image, callback)

rospy.spin()