#! /usr/bin/env python3
import ros
import rospy
import time
import math
import yaml
import tf.transformations as tft

from mavros_msgs.msg import State
from mavros_msgs.msg import PositionTarget

from mavros_msgs.srv import SetMode
from mavros_msgs.srv import CommandBool

from geometry_msgs.msg import Vector3
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion

from smach import State as SmachState, StateMachine

# # 全局定义 见配置文档
# ALITITUDE_TAKEOFF = 2.0
# ALLOW_ERROR = 0.1

# 全局变量
msg = PoseStamped()
current_mode = State()
current_mav_info = PoseStamped()
init_position_take_off = PoseStamped()
initial_pos_recorded = False
flag_init_position = False
local_pub = None
current_state = "TAKEOFF"

# 读取 YAML 配置文档
with open("./config/config.yaml","r") as f:
    params = yaml.safe_load(f)
    
ALITITUDE_TAKEOFF = params["takeoff_altitude"]
ALLOW_ERROR = params["allow_error"]
FORWARD_DISTANCE = params["forward_distance"]

# 日志系统
class LOG_system:
    """
    日志输出系统            

    功能介绍                
    1.PID输出日志              
    2.模式切换日志              
    3.速度控制日志输出
    """
    def __init__(self):
        LOG_system.__init__(self=None)
        
    def PID_log():
        """
        PID输出日志             
        每次调参完成之后输出误差值和调整值              
        """
        rospy.loginfo("PID X error: %.3f, output: %.3f", pid_x.error_p, pid_x.compute(...))
        rospy.loginfo("PID Y error: %.3f, output: %.3f", pid_y.error_p, pid_y.compute(...))
        rospy.loginfo("PID Z error: %.3f, output: %.3f", pid_z.error_p, pid_z.compute(...))
    
    def change_mode_log(tick):
        """
        模式切换输出日志                        
        记录当前状态，x/y/z，误差，tick值               

        传参                
        `tick`                  
        """
        target = PoseStamped()
        rospy.loginfo("TAKEOFF tick: %d, current_pos: (%.2f, %.2f, %.2f), target: (%.2f, %.2f, %.2f)",
                      tick,
                      current_mav_info.pose.position.x,
                      current_mav_info.pose.position.y,
                      current_mav_info.pose.position.z,
                      target.pose.position.x,
                      target.pose.position.y,
                      target.pose.position.z)
        
    def PID_V_log(mode,vel_x,vel_y,vel_z):
        """
         __速度控制日志输出__                
        传参            
        mode vel-x vel-Y vel-Z                  
        当前位置
        """
        rospy.loginfo(f"{mode} PID: vx=%.2f, vy=%.2f, vz=%.2f | pos=%.2f, %.2f, %.2f",
                          vel_x, vel_y, vel_z,
                          current_mav_info.pose.position.x,
                          current_mav_info.pose.position.y,
                          current_mav_info.pose.position.z)


# 状态机
DroneState = [ "TAKEOFF", "FORWARD", "LAND" ] #状态机包含状态
class TakeOff(SmachState):
    def __init__(self, altitude, timeout=15, mode=None):
        SmachState.__init__(self, outcomes=['success','fail'])
        self.altitude = altitude
        self.timeout = timeout
        self.mode = "TakeOff"
    
    def execute(self, userdata):
        rospy.loginfo("Executing state TAKEOFF")
        print("TAKEOFF 起飞 ", self.altitude)
        rate = rospy.Rate(20.0) #HZ
        tick = 0
        target_pose = PoseStamped()
        global current_mav_info, init_position_take_off, local_pub

        while not rospy.is_shutdown():
            # # set target position for takeoff(NO PID)
            # target_pose.pose.position.x = init_position_take_off.pose.position.x
            # target_pose.pose.position.y = init_position_take_off.pose.position.y
            # target_pose.pose.position.z = init_position_take_off.pose.position.z + self.altitude
            
            # set target position for takeoff
            delta_x = target_pose.pose.position.x = pid_x.compute(
                target=init_position_take_off.pose.position.x,
                current=current_mav_info.pose.position.x
            )
            delta_y = target_pose.pose.position.y = pid_y.compute(
                target=init_position_take_off.pose.position.y,
                current=current_mav_info.pose.position.y
            )
            delta_z = target_pose.pose.position.z = pid_z.compute(
                target=init_position_take_off.pose.position.z + ALITITUDE_TAKEOFF,
                current=current_mav_info.pose.position.z
            )
            
            # 速度控制
            vel_x = pid_x.compute(target=init_position_take_off.pose.position.x,
                                  current=current_mav_info.pose.position.x)
            vel_y = pid_y.compute(target=init_position_take_off.pose.position.x,
                                  current=current_mav_info.pose.position.y)
            vel_z = pid_z.compute(target=init_position_take_off.pose.position.z + ALITITUDE_TAKEOFF,
                                  current=current_mav_info.pose.position.z)
            
            # 发布速度
            vel_msg = PositionTarget()
            vel_msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            vel_msg.type_mask = (
                PositionTarget.IGNORE_PX |
                PositionTarget.IGNORE_PY |
                PositionTarget.IGNORE_PZ |
                PositionTarget.IGNORE_AFX |
                PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW 
            )
            vel_msg.velocity.x = vel_x
            vel_msg.velocity.y = vel_y
            vel_msg.velocity.z = vel_z
            vel_msg.header.stamp = rospy.Time.now()
            local_pub.publish(vel_msg)
            
            #LOG
            LOG_system.PID_log()
            LOG_system.PID_V_log(self.mode, vel_x, vel_y, vel_z)
            
            # 综合执行
            target_pose.pose.position.x = init_position_take_off.pose.position.x + delta_x
            target_pose.pose.position.y = init_position_take_off.pose.position.y + delta_y
            target_pose.pose.position.z = init_position_take_off.pose.position.z + delta_z
            
            local_pub.publish(target_pose)

            # check if current position is close enough to target position
            if (math.fabs(current_mav_info.pose.position.x - target_pose.pose.position.x) < ALLOW_ERROR and
                math.fabs(current_mav_info.pose.position.y - target_pose.pose.position.y) < ALLOW_ERROR and
                math.fabs(current_mav_info.pose.position.z - target_pose.pose.position.z) < ALLOW_ERROR):
                tick += 1
                rospy.loginfo("TAKEOFF count: %d" % tick)
                rospy.loginfo("无人机已达到起飞高度，进入 FORWARD 状态")
                print("无人机已达到起飞高度，进入 FORWARD 状态")
                LOG_system.change_mode_log(tick)
            else:
                tick = 0

            if tick >= 20:
                LOG_system.change_mode_log(tick)
                rospy.loginfo("TAKEOFF stable. -> FORWARD")
                print("TAKEOFF stable. -> FORWARD")
                return "success"
            
            rate.sleep()

class Forward(SmachState):
    def __init__(self, distance,mode=None):
        SmachState.__init__(self, outcomes=['success'])
        self.distance = distance
        self.mode = "Forward"
    
    def execute(self, userdata):
        rospy.loginfo("Executing state FORWARD")
        print("FORWARD 前进 ", self.distance)
        rate = rospy.Rate(20.0) #HZ
        tick = 0
        target_pose = PoseStamped()
        global current_mav_info, init_position_take_off, local_pub

        while not rospy.is_shutdown():
            # # set target position for forward(NO PID)
            # target_pose.pose.position.x = init_position_take_off.pose.position.x + self.distance
            # target_pose.pose.position.y = init_position_take_off.pose.position.y
            # target_pose.pose.position.z = init_position_take_off.pose.position.z
            
            # set target position for takeoff
            delta_x = target_pose.pose.position.x = pid_x.compute(
                target=init_position_take_off.pose.position.x + FORWARD_DISTANCE,
                current=current_mav_info.pose.position.x
            )
            delta_y = target_pose.pose.position.y = pid_y.compute(
                target=init_position_take_off.pose.position.y,
                current=current_mav_info.pose.position.y
            )
            delta_z = target_pose.pose.position.z = pid_z.compute(
                target=init_position_take_off.pose.position.z,
                current=current_mav_info.pose.position.z
            )
            
            # 速度控制
            vel_x = pid_x.compute(target=init_position_take_off.pose.position.x + FORWARD_DISTANCE,
                                  current=current_mav_info.pose.position.x)
            vel_y = pid_y.compute(target=init_position_take_off.pose.position.x,
                                  current=current_mav_info.pose.position.y)
            vel_z = pid_z.compute(target=init_position_take_off.pose.position.z,
                                  current=current_mav_info.pose.position.z)
            
            # 发布速度
            vel_msg = PositionTarget()
            vel_msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            vel_msg.type_mask = (
                PositionTarget.IGNORE_PX |
                PositionTarget.IGNORE_PY |
                PositionTarget.IGNORE_PZ |
                PositionTarget.IGNORE_AFX |
                PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW 
            )
            vel_msg.velocity.x = vel_x
            vel_msg.velocity.y = vel_y
            vel_msg.velocity.z = vel_z
            vel_msg.header.stamp = rospy.Time.now()
            local_pub.publish(vel_msg)
            
            #LOG
            LOG_system.PID_log()
            LOG_system.PID_V_log(self.mode, vel_x, vel_y, vel_z)
            
            # 综合执行
            target_pose.pose.position.x = init_position_take_off.pose.position.x + delta_x
            target_pose.pose.position.y = init_position_take_off.pose.position.y + delta_y
            target_pose.pose.position.z = init_position_take_off.pose.position.z + delta_z
            
            local_pub.publish(target_pose)

            # check if current position is close enough to target position
            if (math.fabs(current_mav_info.pose.position.x - target_pose.pose.position.x) < ALLOW_ERROR and
                math.fabs(current_mav_info.pose.position.y - target_pose.pose.position.y) < ALLOW_ERROR and
                math.fabs(current_mav_info.pose.position.z - target_pose.pose.position.z) < ALLOW_ERROR):
                tick += 1
                rospy.loginfo("FORWARD count: %d" % tick)
                rospy.loginfo("无人机已达到前进目标位置，进入 LAND 状态")
                print("无人机已达到前进目标位置，进入 LAND 状态")
                LOG_system.change_mode_log(tick)
            else:
                LOG_system.change_mode_log(tick)
                tick = 0

            if tick >= 20:
                LOG_system.change_mode_log(tick)
                rospy.loginfo("FORWARD OK. -> LAND")
                print("FORWARD OK. -> LAND")
                return "success"
    
class Land(SmachState):
    def __init__(self, set_mode_client):
        SmachState.__init__(self, outcomes=['success'])
        self.set_mode_client = set_mode_client

    def execute(self, userdata):
        rospy.loginfo("Executing state LAND")
        print("LAND 降落")
        try:
            land_mode = SetMode()
            land_mode.custom_mode = "AUTO.LAND"
            land_response = self.set_mode_client(0, land_mode.custom_mode)
            if land_response.mode_sent:
                rospy.loginfo("Landing command sent.")
        except rospy.ServiceException as e:
            rospy.logerr("Landing failed: %s" % e)
        return "success"

#TODO
class PID:
    """
    PID控制器类，包含比例、积分、微分三个部分的计算             
    需要提供当前误差、上一次误差、积分和微分的计算                  
    还需要提供`PID`参数`Kp`、`Ki`、`Kd`
    """
    def __init__(self, kp=0, ki=0, kd=0, output_limit=0, separate_interal=0):
        """
        参数参考：          
        `error_p`: 当前误差           
        `error_i`: 误差积分(累计误差)             
        `error_d`: 误差微分(当前误差与上一次误差的差值)           

        `Kp`: 比例增益(比例系数)              
        `Ki`: 积分增益(积分系数)              
        `Kd`: 微分增益(微分系数)              

        `output_limit`: 输出限制，防止过大的控制输出              
        `separate_interal`: 分离积分区间，当误差超过该值时，积分部分不再累积，防止积分过大导致系统不稳定              
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        self.separate_interal = separate_interal
        
        self.error_p = 0.0
        self.error_i = 0.0
        self.error_d = 0.0
        self.error_last = 0.0
        
    def reset(self):
        """重置PID控制器的状态，清除误差积累和上一次误差"""
        self.error_p = 0.0
        self.error_i = 0.0
        self.error_d = 0.0
        self.error_last = 0.0
        
    def set_kp(self, kp):
        """设置比例增益"""
        self.kp = kp
        
    def set_ki(self, ki):
        """设置积分增益"""
        self.ki = ki
        
    def set_kd(self, kd):
        """设置微分增益"""
        self.kd = kd
        
    def set_output_limit(self, output_limit):
        """设置输出限制"""
        self.output_limit = output_limit
        
    def set_separate_interal(self, separate_interal):
        """设置分离积分区间"""
        self.separate_interal = separate_interal
        
    def compute(self, target, current):
        """计算PID控制输出"""
        self.error_p = target - current
        
        # 积分分离
        if abs(self.error_p) < self.separate_interal:
            self.error_i += self.error_p
        else:
            self.error_i = 0.0
            
        # 微分计算
        self.error_d = self.error_p - self.error_last
        
        output = self.kp * self.error_p + self.ki * self.error_i + self.kd * self.error_d
        self.error_last = self.error_p
        
        # 输出限制
        if self.output_limit != 0:
            output = max(min(output, self.output_limit), -self.output_limit)
            
        return output

# creat PID
pid_x = PID(**params["pid"]["x"])
pid_y = PID(**params["pid"]["y"])
pid_z = PID(**params["pid"]["z"])

def yaw_test(yaw_set):
    yaw_set = PositionTarget()

    yaw_set.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    yaw_set.type_mask = (
        PositionTarget.IGNORE_AFX |
        PositionTarget.IGNORE_AFY |
        PositionTarget.IGNORE_AFZ |
        PositionTarget.IGNORE_VX |
        PositionTarget.IGNORE_VY |
        PositionTarget.IGNORE_VZ |
        PositionTarget.IGNORE_PX |
        PositionTarget.IGNORE_PY |
        PositionTarget.IGNORE_PZ |
        PositionTarget.IGNORE_YAW
    )

    yaw_set.velocity.x = 0.0
    yaw_set.velocity.y = 0.0
    yaw_set.velocity.z = 0.0
    yaw_set.yaw_rate = params["yaw_rate"]

    yaw_set.header.stamp = rospy.Time.now()
    """
    yaw_set.coordinate_frame  // 坐标系类型
    yaw_set.type_mask        // 哪些值要忽略，哪些值要生效
    yaw_set.position         // 位置
    yaw_set.velocity         // 速度
    yaw_set.acceleration_or_force  // 加速度或力
    yaw_set.yaw              // 偏航角
    yaw_set.yaw_rate         // 偏航速度
    """
    local_pub.publish(yaw_set)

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
    
    #实时更新无人机位置信息
    current_mav_info.pose.position.x = msg.pose.position.x
    current_mav_info.pose.position.y = msg.pose.position.y
    current_mav_info.pose.position.z = msg.pose.position.z

# 创建四元数
def create_quaternion_from_yaw(yaw_degrees):
    """
    根据偏航角生成 geometry_msgs/Quaternion
    :param yaw_degrees: 偏航角，单位为度
    :return: geometry_msgs/Quaternion
    """
    yaw_radians = math.radians(yaw_degrees)

    #roll = pitch = 0
    q_list = tft.quaternion_from_euler(0, 0, yaw_radians) # roll = 0, pitch = 0, yaw = yaw_radians

    quat_msg = Quaternion()
    quat_msg.x = q_list[0]
    quat_msg.y = q_list[1]
    quat_msg.z = q_list[2]
    quat_msg.w = q_list[3]

    return quat_msg

# 主函数
def main():
    global local_pub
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
    rate = rospy.Rate(20.0) #HZ
    for i in range(20):
        local_pub.publish(pose)
        rate.sleep()

    MODE = params["mode"]

    while not rospy.is_shutdown():
        if (rospy.Time.now() - last_request) > rospy.Duration(1.0):
            set_mode_success = False
            try:
                set_mode_response = set_mode_client(0, MODE)
                if set_mode_response.mode_sent:
                    rospy.loginfo("切换到 %s 成功" % MODE)
                    set_mode_success = True
            except rospy.ServiceException as e:
                rospy.logerr("模式切换失败: %s" % e)

            try:
                arm_response = arming_client(arm_cmd.value)
                if arm_response.success:
                    rospy.loginfo("无人机解锁成功")
                    set_mode_success = set_mode_success and True
            except rospy.ServiceException as e:
                rospy.logerr("解锁失败: %s" % e)

            if set_mode_success:
                break

            last_request = rospy.Time.now()

        last_request = rospy.Time.now()

    sm = StateMachine(outcomes=['END'])
    with sm:
        StateMachine.add('TAKEOFF', TakeOff(ALITITUDE_TAKEOFF), transitions={'success':'FORWARD'})
        StateMachine.add('FORWARD', Forward(FORWARD_DISTANCE), transitions={'success':'LAND'})
        StateMachine.add('LAND', Land(set_mode_client), transitions={'success':'END'})

    outcome = sm.execute()
    rospy.loginfo("状态机执行完成，结果: %s" % outcome)
    print("状态机执行完成，结果: %s" % outcome)
    print("Test Over!!!!!!!!!!!!!!!!!!!!!!!!!")

if __name__ == '__main__':
    main()
    rospy.loginfo("程序结束，节点关闭")
    print("程序结束，节点关闭")