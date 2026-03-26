#!/usr/bin/env python3
"""
外接相机使用 topic `/usb_cam/image_raw`，光流使用 `/mavros/px4flow/optical_flow_rad`。
"""

import os
import rospy
import yaml # type: ignore
import math
import threading
from threading import Lock

from mavros_msgs.msg import State
from mavros_msgs.msg import PositionTarget
from mavros_msgs.msg import StatusText
from mavros_msgs.srv import SetMode, CommandBool

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
# optical_flow topics may use mavros_msgs/OpticalFlowRad
try:
    from mavros_msgs.msg import OpticalFlowRad
except ImportError:
    OpticalFlowRad = None

from smach import StateMachine

from states import TakeOff, Forward, Land
from core.drone import Drone
from utils.err_cb import Error_log
from utils.PID import PID

class HardwareInterface:
    # 外接硬件接口
    def __init__(self):
        self.camera_image = None
        self.motion_flow = None
        self.lock = Lock()
        self.camera_ready = False
        self.flow_ready = False

        self.camera_sub = rospy.Subscriber(
            '/usb_cam/image_raw', Image, self.camera_cb, queue_size=1, buff_size=2**24
        )
        if OpticalFlowRad is not None:
            self.flow_sub = rospy.Subscriber(
                '/mavros/px4flow/optical_flow_rad', OpticalFlowRad, self.flow_cb, queue_size=5
            )
        self.status_sub = rospy.Subscriber(
            '/mavros/statustext/recv', StatusText, Error_log.handle_statustext, queue_size=5
        )

    def camera_cb(self, msg):
        with self.lock:
            self.camera_image = msg
            self.camera_ready = True
        rospy.logdebug('[HW] USB_CAM image frame received')

    def flow_cb(self, msg):
        with self.lock:
            self.motion_flow = msg
            self.flow_ready = True
        rospy.logdebug('[HW] Optical flow frame received')

    def check_health(self):
        with self.lock:
            return self.camera_ready, self.flow_ready

def safe_load_yaml(file_path):
    if not os.path.isfile(file_path):
        rospy.logerr('[CONFIG] 配置文件不存在: %s', file_path)
        raise FileNotFoundError(file_path)
    with open(file_path, 'r') as f:
        params = yaml.safe_load(f)
        rospy.loginfo('[CONFIG] 参数加载成功: %s', file_path)
        return params


def init_pid_from_config(pid_cfg):
    pid_x = PID(**pid_cfg.get('x', {}))
    pid_y = PID(**pid_cfg.get('y', {}))
    pid_z = PID(**pid_cfg.get('z', {}))
    rospy.loginfo('[PID] 初始化 PID (x,y,z): %s %s %s', pid_cfg['x'], pid_cfg['y'], pid_cfg['z'])
    return pid_x, pid_y, pid_z


def wait_for_connection(drone, timeout=30.0):
    start_ts = rospy.Time.now()
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        if drone.state.connected and drone.init_ok:
            rospy.loginfo('[MAVROS] 已连接且获取到了初始位置')
            return True
        if (rospy.Time.now() - start_ts).to_sec() > timeout:
            rospy.logwarn('[MAVROS] 等待连接超时 %ds，当前 state=%s', timeout, drone.state)
            return False
        rospy.loginfo_throttle(2, '[MAVROS] 等待连接：%s, 初始位置=%s', drone.state.connected, drone.init_ok)
        rate.sleep()
    return False


def set_mode_and_arm(set_mode_client, arming_client, mode='OFFBOARD'):
    try:
        set_mode_resp = set_mode_client(0, mode)
        if not set_mode_resp.mode_sent:
            rospy.logerr('[ARM] 模式切换失败：%s', mode)
            return False
        rospy.loginfo('[ARM] 模式已切换为 %s', mode)
    except rospy.ServiceException as e:
        rospy.logerr('[ARM] 模式切换服务错误：%s', e)
        return False

    try:
        arm_resp = arming_client(True)
        if not arm_resp.success:
            rospy.logerr('[ARM] 解锁失败')
            return False
        rospy.loginfo('[ARM] 解锁成功')
        return True
    except rospy.ServiceException as e:
        rospy.logerr('[ARM] 解锁服务错误：%s', e)
        return False


def main():
    # 节点初始化
    rospy.init_node('pipeline_control_node', anonymous=False)
    rospy.loginfo('pipeline_control_node 启动')

    # 读取配置文件（可通过 rosparam ~config_yaml 覆盖）
    node_dir = os.path.dirname(os.path.realpath(__file__))
    config_file = rospy.get_param('~config_yaml', os.path.join(node_dir, 'config/config.yaml'))

    params = safe_load_yaml(config_file)
    takeoff_altitude = float(params.get('takeoff_altitude', 1.0))
    allow_error = float(params.get('allow_error', 0.2))
    forward_distance = float(params.get('forward_distance', 2.0))
    mode = str(params.get('mode', 'OFFBOARD'))

    # PID 控制器参数（当前状态机没有直接使用，作为扩展准备）
    pid_controller = init_pid_from_config(params.get('pid', {}))

    # 硬件面向接口，用于日志和健康监测（USB_CAM/光流/错误消息）
    hw = HardwareInterface()

    # 主控制器：核心的 Drone 类在 core/drone.py 中，封装了状态和位置数据
    drone = Drone()

    rospy.wait_for_service('mavros/set_mode', timeout=10)
    rospy.wait_for_service('mavros/cmd/arming', timeout=10)
    set_mode_client = rospy.ServiceProxy('mavros/set_mode', SetMode)
    arming_client = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)

    if not wait_for_connection(drone, timeout=40):
        rospy.logerr('[STARTUP] MAVROS 连接失败, 退出')
        return

    # 悬空安全点先输出几次 setpoint 保证 Flight Stack 可以进入 OFFBOARD
    rate = rospy.Rate(20)
    for i in range(50):
        if rospy.is_shutdown():
            return
        drone.send_position(drone.init_pose.pose.position.x,
                            drone.init_pose.pose.position.y,
                            drone.init_pose.pose.position.z)
        rate.sleep()

    if not set_mode_and_arm(set_mode_client, arming_client, mode):
        rospy.logerr('[STARTUP] 上锁/模式设置失败, 退出')
        return

    def keep_setpoint_alive():
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            drone.send_position(
                drone.pose.pose.position.x,
                drone.pose.pose.position.y,
                drone.pose.pose.position.z
            )
            rate.sleep()
        
    threading.Thread(target=keep_setpoint_alive, daemon=True).start()

    sm = StateMachine(outcomes=['END'])
    sm.userdata.drone = drone

    with sm:
        sm.add(
            'TAKEOFF',
            TakeOff(takeoff_altitude, allow_error, drone.pose, drone.init_pose, drone.pos_pub),
            transitions={'success': 'FORWARD', 'fail': 'LAND'}
        )
        sm.add(
            'FORWARD',
            Forward(forward_distance, takeoff_altitude, allow_error, drone.pose, drone.init_pose, drone.pos_pub),
            transitions={'success': 'LAND', 'fail': 'LAND'}
        )
        sm.add(
            'LAND',
            Land(set_mode_client),
            transitions={'success': 'END', 'fail': 'END'}
        )

    rospy.on_shutdown(lambda: rospy.loginfo('[SHUTDOWN] 结束运行'))

    rospy.loginfo('[SMACH] 状态机开始执行')
    outcome = sm.execute()
    rospy.loginfo('[SMACH] 状态机结束, 结果: %s', outcome)


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        rospy.logwarn('[MAIN] ROS 中断，安全结束')
    except Exception as e:
        rospy.logerr('[MAIN] 未捕获异常: %s', e)
        raise
