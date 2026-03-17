#!/usr/bin/env python3
import mavros
import mavros_msgs
import mavros_msgs.msg
import rospy
import time
import math
import tf.transformations as tft

from mavros_msgs.msg import State
from mavros_msgs.msg import PositionTarget

from mavros_msgs.srv import SetMode
from mavros_msgs.srv import CommandBool

from geometry_msgs.msg import Vector3
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion

from smach import State as SmachState, StateMachine

# 全局定义
ALITITUDE_TAKEOFF = 2.0
ALLOW_ERROR = 0.1

# 全局变量
# 重命名全局变量，避免和回调函数参数冲突
global_pose_msg = PoseStamped()
current_mode = State()
current_mav_info = PoseStamped()
init_position_take_off = PoseStamped()
initial_pos_recorded = False
flag_init_position = False
local_pub = None
current_state = "TAKEOFF"
# 新增：用于存储错误信息
error_message = ""

# 状态机
DroneState = ["TAKEOFF", "FORWARD", "LAND"]  # 状态机包含状态
# class STATUE:
#     class TakeOff(SmachState):
#         def __init__(self, altitude):
#             SmachState.__init__(self, outcomes=['success'])
#             self.altitude = altitude
        
#         def execute(self, userdata):
#             rospy.loginfo("Executing state TAKEOFF")
#             print("TAKEOFF 起飞 ", self.altitude)
#             rate = rospy.Rate(20.0)  # HZ
#             tick = 0
#             target_pose = PoseStamped()
#             global current_mav_info, init_position_take_off, local_pub

#             while not rospy.is_shutdown():
#                 # set target position for takeoff
#                 target_pose.pose.position.x = init_position_take_off.pose.position.x
#                 target_pose.pose.position.y = init_position_take_off.pose.position.y
#                 target_pose.pose.position.z = init_position_take_off.pose.position.z + self.altitude
#                 local_pub.publish(target_pose)

#                 # check if current position is close enough to target position
#                 if (math.fabs(current_mav_info.pose.position.x - target_pose.pose.position.x) < ALLOW_ERROR and
#                     math.fabs(current_mav_info.pose.position.y - target_pose.pose.position.y) < ALLOW_ERROR and
#                     math.fabs(current_mav_info.pose.position.z - target_pose.pose.position.z) < ALLOW_ERROR):
#                     tick += 1
#                     rospy.loginfo("TAKEOFF count: %d" % tick)
#                     rospy.loginfo("无人机已达到起飞高度，进入 FORWARD 状态")
#                     print("无人机已达到起飞高度，进入 FORWARD 状态")
#                 else:
#                     tick = 0

#                 if tick >= 20:
#                     rospy.loginfo("TAKEOFF stable. -> FORWARD")
#                     print("TAKEOFF stable. -> FORWARD")
#                     return "success"
                
#                 rate.sleep()
        
#     class Forward(SmachState):
#         def __init__(self, distance):
#             SmachState.__init__(self, outcomes=['success'])
#             self.distance = distance
        
#         def execute(self, userdata):
#             rospy.loginfo("Executing state FORWARD")
#             print("FORWARD 前进 ", self.distance)
#             rate = rospy.Rate(20.0)  # HZ
#             tick = 0
#             target_pose = PoseStamped()
#             global current_mav_info, init_position_take_off, local_pub

#             while not rospy.is_shutdown():
#                 # set target position for forward
#                 target_pose.pose.position.x = init_position_take_off.pose.position.x + self.distance
#                 target_pose.pose.position.y = init_position_take_off.pose.position.y
#                 target_pose.pose.position.z = init_position_take_off.pose.position.z + ALITITUDE_TAKEOFF
#                 local_pub.publish(target_pose)

#                 # check if current position is close enough to target position
#                 if (math.fabs(current_mav_info.pose.position.x - target_pose.pose.position.x) < ALLOW_ERROR and
#                     math.fabs(current_mav_info.pose.position.y - target_pose.pose.position.y) < ALLOW_ERROR and
#                     math.fabs(current_mav_info.pose.position.z - target_pose.pose.position.z) < ALLOW_ERROR):
#                     tick += 1
#                     rospy.loginfo("FORWARD count: %d" % tick)
#                     rospy.loginfo("无人机已达到前进目标位置，进入 LAND 状态")
#                     print("无人机已达到前进目标位置，进入 LAND 状态")
#                 else:
#                     tick = 0

#                 if tick >= 20:
#                     rospy.loginfo("FORWARD OK. -> LAND")
#                     print("FORWARD OK. -> LAND")
#                     return "success"
                
#                 rate.sleep()
        
#     class Land(SmachState):
#         def __init__(self, set_mode_client):
#             SmachState.__init__(self, outcomes=['success'])
#             self.set_mode_client = set_mode_client

#         def execute(self, userdata):
#             rospy.loginfo("Executing state LAND")
#             print("LAND 降落")
#             try:
#                 # 修正SetMode调用方式
#                 land_response = self.set_mode_client(0, "AUTO.LAND")
#                 if land_response.mode_sent:
#                     rospy.loginfo("Landing command sent.")
#             except rospy.ServiceException as e:
#                 # 记录错误信息
#                 global error_message
#                 error_message = str(e)
#                 rospy.logerr("Landing failed: %s" % e)
#             return "success"

# 错误报告类 - 修复
# class Error_log:
#     """
#     **错误类型解析**                    
#     需要满足的起飞条件                              
#     1. 飞机初始化完成                
#     系统不可以处于 `INITIALISING` `CALIBRATING` `BOOT`   
#     否则会处于`Arming denied: system not ready`                            
#     2. IMU正常                          
#     否则报错`PreArm: Gyro not healthy`              
#     3. 油门最低（RC）模式               
#     否则`Arming denied: throttle too high`              
#     4. 电池健康                        
#     否则`Arming denied: battery low`              
#     5. EKF正常                  
#     否则`Arming denied: EKF not ready`              
#     6. 没有FailSafe             

#     **一些模式的要求**      
#     ### PX4手动模式                                    
#     MANUAL          
#     IMU正常  RC存在  油门最低                  
#     STABILIZED                  
#     IMU正常  姿态估计稳定               
#     ARCO        
#     IMU   角速度估计              
#     RATTITUDE           
#     小角度 → Stabilized                 
#     大角度 → Acro                       
#     ### PX4半自动模式（不要求GPS）           
#     ALTCTL                  
#     IMU  气压计  高度估计             
#     POSCTL                  
#     **必须要`local position estimate`**             
#     ### PX4自动模式                 
#     AUTO.MISSION                
#     任务存在   GPS定位     home position   EKF稳定               
#     AUTO.LOITER            
#     GPS定位   home position                        
#     AUTO.RTL             
#     home position  GPS              
#     AUTO.TAKEOFF            
#     GPS   home position                           
#     AUTO.LAND         
#     高度估计                                      
#     ### PX4外部控制模式 **OFFBOARD**             
#     必须要有Home Position                  
#     """
#     def __init__(self):
#         pass
    
#     # 修复：添加self参数，修改错误信息获取方式
#     def error(self, err_msg="No error"):
#         """
#         错误日志输出方法
#         :param err_msg: 错误信息字符串
#         """
#         rospy.loginfo("PX4 message: %s", err_msg)

#         if "home position" in err_msg.lower():
#             rospy.logwarn("Home Position Missing")

#         if "FCU" in err_msg:
#             rospy.logwarn("飞控未连接")

# def yaw_test(yaw_set):
#     yaw_set = PositionTarget()

#     yaw_set.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
#     yaw_set.type_mask = (
#         PositionTarget.IGNORE_AFX |
#         PositionTarget.IGNORE_AFY |
#         PositionTarget.IGNORE_AFZ |
#         PositionTarget.IGNORE_VX |
#         PositionTarget.IGNORE_VY |
#         PositionTarget.IGNORE_VZ |
#         PositionTarget.IGNORE_PX |
#         PositionTarget.IGNORE_PY |
#         PositionTarget.IGNORE_PZ |
#         PositionTarget.IGNORE_YAW
#     )

#     yaw_set.velocity.x = 0.0
#     yaw_set.velocity.y = 0.0
#     yaw_set.velocity.z = 0.0
#     yaw_set.yaw_rate = 0.135

#     yaw_set.header.stamp = rospy.Time.now()
#     """
#     yaw_set.coordinate_frame  // 坐标系类型
#     yaw_set.type_mask        // 哪些值要忽略，哪些值要生效
#     yaw_set.position         // 位置
#     yaw_set.velocity         // 速度
#     yaw_set.acceleration_or_force  // 加速度或力
#     yaw_set.yaw              // 偏航角
#     yaw_set.yaw_rate         // 偏航速度
#     """
#     yaw_pub = rospy.Publisher(
#     "/mavros/setpoint_raw/local",
#     PositionTarget,
#     queue_size=10
#     )
#     yaw_pub.publish(yaw_set)

# 回调函数
def state_cb(msg):
    global current_mode
    current_mode = msg

def pose_cb(msg):
    global flag_init_position, init_position_take_off, current_mav_info

    if (not flag_init_position and msg.pose.position.z != 0.0):
        init_position_take_off.pose.position.x = msg.pose.position.x
        init_position_take_off.pose.position.y = msg.pose.position.y
        init_position_take_off.pose.position.z = msg.pose.position.z
        flag_init_position = True
        print("记录初始位置成功！")
        rospy.loginfo("记录初始位置成功！")
    
    # 实时更新无人机位置信息
    current_mav_info.pose.position.x = msg.pose.position.x
    current_mav_info.pose.position.y = msg.pose.position.y
    current_mav_info.pose.position.z = msg.pose.position.z

# # 创建四元数
# def create_quaternion_from_yaw(yaw_degrees):
#     """
#     根据偏航角生成 geometry_msgs/Quaternion
#     :param yaw_degrees: 偏航角，单位为度
#     :return: geometry_msgs/Quaternion
#     """
#     yaw_radians = math.radians(yaw_degrees)

#     # roll = pitch = 0
#     q_list = tft.quaternion_from_euler(0, 0, yaw_radians)  # roll = 0, pitch = 0, yaw = yaw_radians

#     quat_msg = Quaternion()
#     quat_msg.x = q_list[0]
#     quat_msg.y = q_list[1]
#     quat_msg.z = q_list[2]
#     quat_msg.w = q_list[3]

#     return quat_msg

# 主函数
def main():
    global local_pub, error_message
    local_pub = rospy.Publisher("mavros/setpoint_position/local", PoseStamped, queue_size=10)

    rospy.init_node("test1_node", anonymous=True)

    # Publisher & Subscriber
    rospy.Subscriber("mavros/state", State, state_cb)
    rospy.Subscriber("mavros/local_position/pose", PoseStamped, pose_cb)

    # wait for set_mode and arming services
    rospy.wait_for_service('/mavros/set_mode')
    set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)
    rospy.wait_for_service('/mavros/cmd/arming')
    arming_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)

    arm_cmd = CommandBool()
    arm_cmd.value = True
    last_request = rospy.Time.now()

    pose = PoseStamped()
    rate = rospy.Rate(20.0)  # HZ
    for i in range(20):
        local_pub.publish(pose)
        rate.sleep()

    MODE = "ALTCTL"
    # 创建Error_log实例
    error_logger = Error_log()

    while not rospy.is_shutdown():
        if (rospy.Time.now() - last_request) > rospy.Duration(1.0):
            set_mode_success = False
            
            # 调用错误日志（初始无错误）
            error_logger.error(error_message if error_message else "No error detected")
            
            try:
                set_mode_response = set_mode_client(0, MODE)
                if set_mode_response.mode_sent:
                    rospy.loginfo("切换到 %s 成功" % MODE)
                    set_mode_success = True
            except rospy.ServiceException as e:
                # 记录并输出错误信息
                error_message = str(e)
                error_logger.error(error_message)
                rospy.logerr("模式切换失败: %s" % e)

            try:
                arm_response = arming_client(arm_cmd.value)
                if arm_response.success:
                    rospy.loginfo("无人机解锁成功")
                    set_mode_success = set_mode_success and True
            except rospy.ServiceException as e:
                # 记录并输出错误信息
                error_message = str(e)
                error_logger.error(error_message)
                rospy.logerr("解锁失败: %s" % e)

            if set_mode_success:
                break

            last_request = rospy.Time.now()

        rate.sleep()  # 修复：添加rate.sleep()避免循环过快

    sm = StateMachine(outcomes=['END'])
    with sm:
        StateMachine.add('TAKEOFF', STATUE.TakeOff(ALITITUDE_TAKEOFF), transitions={'success':'FORWARD'})
        StateMachine.add('FORWARD', STATUE.Forward(2.0), transitions={'success':'LAND'})
        StateMachine.add('LAND', STATUE.Land(set_mode_client), transitions={'success':'END'})

    outcome = sm.execute()
    rospy.loginfo("状态机执行完成，结果: %s" % outcome)
    print("状态机执行完成，结果: %s" % outcome)
    print("Test Over!!!!!!!!!!!!!!!!!!!!!!!!!")

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        rospy.loginfo("程序被中断")
    rospy.loginfo("程序结束，节点关闭")
    print("程序结束，节点关闭")