# import rospy
# from geometry_msgs.msg import PoseStamped
# from mavros_msgs.msg import State
# from mavros_msgs.srv import CommandBool, SetMode

# rate = rospy.Rate(20)
# target_pose = PoseStamped()


# # 1. 先循环发 setpoint（至少10次）
# for i in range(20):
#     pub.publish(target_pose)
#     rate.sleep()

# # 2. 切 OFFBOARD
# set_mode("OFFBOARD")

# # 3. ARM
# arm()

# # 4. 持续发布（不能停！）
# while True:
#     pub.publish(target_pose)
#     rate.sleep()