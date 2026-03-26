#!/usr/bin/env python3
import rospy
from mavros_msgs.msg import PositionTarget
from mavros_msgs.srv import SetMode, CommandBool
from geometry_msgs.msg import PoseStamped

def send_setpoint(pub, x, y, z):
    msg = PositionTarget()
    msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    # 忽略速度、加速度、偏航等，只控制位置
    msg.type_mask = (
        PositionTarget.IGNORE_VX |
        PositionTarget.IGNORE_VY |
        PositionTarget.IGNORE_VZ |
        PositionTarget.IGNORE_AFX |
        PositionTarget.IGNORE_AFY |
        PositionTarget.IGNORE_AFZ |
        PositionTarget.IGNORE_YAW |
        PositionTarget.IGNORE_YAW_RATE
    )
    msg.position.x = x
    msg.position.y = y
    msg.position.z = z
    pub.publish(msg)

def main():
    rospy.init_node("offboard_flow_test")

    # 发布 OFFBOARD setpoint
    pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
    rate = rospy.Rate(20)

    # 等待飞控连接
    rospy.loginfo("等待飞控连接...")
    rospy.sleep(2.0)

    # 连续发送 setpoint，确保 OFFBOARD 模式可切换
    for _ in range(100):
        send_setpoint(pub, 0, 0, 0.5)
        rate.sleep()

    # 切换 OFFBOARD
    rospy.wait_for_service('/mavros/set_mode')
    set_mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
    res = set_mode_srv(custom_mode="OFFBOARD")
    rospy.loginfo("OFFBOARD 模式切换: %s" % res.mode_sent)

    # 解锁
    rospy.wait_for_service('/mavros/cmd/arming')
    arming_srv = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
    res = arming_srv(True)
    rospy.loginfo("无人机解锁: %s" % res.success)

    # 起飞到 1m
    rospy.loginfo("起飞中...")
    z = 0.5
    while z < 1.0 and not rospy.is_shutdown():
        z += 0.01
        send_setpoint(pub, 0, 0, z)
        rate.sleep()

    rospy.loginfo("悬停...")
    for _ in range(100):
        send_setpoint(pub, 0, 0, z)
        rate.sleep()

    # XY 前进 (慢速)
    rospy.loginfo("前进中...")
    x = 0
    for i in range(50):  # 前进 50 次，每次 0.02m -> 总前进 ~1m
        x += 0.02
        send_setpoint(pub, x, 0, z)
        rate.sleep()

    rospy.loginfo("开始降落...")
    while z > 0.05 and not rospy.is_shutdown():
        z -= 0.01
        send_setpoint(pub, x, 0, z)
        rate.sleep()

    # 降落完成，解锁
    arming_srv(False)
    rospy.loginfo("降落完成，无人机锁定。")

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass