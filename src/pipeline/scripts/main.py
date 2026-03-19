#!/usr/bin/env python3
"""
外接相机使用 topic `/usb_cam/image_raw`，光流使用 `/mavros/px4flow/optical_flow_rad`。
"""

import os
import rospy
import yaml
import math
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


def log_fcu_diagnostics(drone):
    home = drone.home_position
    ext = drone.extended_state
    prearm = getattr(Error_log, 'last_status_text', None)

    try:
        arm_check = rospy.get_param('/mavros/param/ARMING_CHECK')
    except KeyError:
        arm_check = None

    try:
        com_arm_wo_rc = rospy.get_param('/mavros/param/COM_ARM_WO_RC')
    except KeyError:
        com_arm_wo_rc = None

    try:
        com_arm_w_o_gps = rospy.get_param('/mavros/param/COM_ARM_WO_GPS')
    except KeyError:
        com_arm_w_o_gps = None

    rospy.logwarn('[DIAG] MAVROS 状态: system_status=%s mode=%s armed=%s', drone.state.system_status, drone.state.mode, drone.state.armed)
    rospy.logwarn('[DIAG] home_position: %s', home)
    rospy.logwarn('[DIAG] extended_state: landed_state=%s vtol_state=%s', getattr(ext, 'landed_state', None), getattr(ext, 'vtol_state', None))
    rospy.logwarn('[DIAG] prearm status_text=%s', prearm)
    rospy.logwarn('[DIAG] arming params: ARMING_CHECK=%s COM_ARM_WO_RC=%s COM_ARM_WO_GPS=%s', arm_check, com_arm_wo_rc, com_arm_w_o_gps)


def wait_for_connection(drone, timeout=30.0):
    start_ts = rospy.Time.now()
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        # 等待连接 + 位置初始化 + FCU 状态可 arm
        connected_ok = drone.state.connected and drone.init_ok
        system_ok = drone.state.system_status in [4, 5, 6, 7, 8]  # STANDBY / ACTIVE / CRITICAL / EMERGENCY / POWEROFF

        if connected_ok and system_ok:
            rospy.loginfo('[MAVROS] 已连接、初始位置已记录且 FCU 状态健康（system_status=%s）', drone.state.system_status)
            return True

        if connected_ok and not system_ok:
            rospy.logwarn_throttle(2, '[MAVROS] 已连接、初始位置已记录，但 FCU system_status=%s，等待健康状态', drone.state.system_status)

            # 软触发诊断：system_status=0 时打印 home/ekf/prearm 详细信息
            log_fcu_diagnostics(drone)

            # 容错：如果 10s 以上仍然出现 system_status=0，就放宽限制继续启动（适用于该平台死锁情况）
            if (rospy.Time.now() - start_ts).to_sec() > 10.0:
                rospy.logwarn('[MAVROS] 等待 system_status 过久(%s)，放宽要求继续启动（后续仍会继续尝试 ARM）', drone.state.system_status)
                return True
        else:
            rospy.loginfo_throttle(2, '[MAVROS] 等待连接：%s, 初始位置=%s, system_status=%s, mode=%s', drone.state.connected, drone.init_ok, drone.state.system_status, drone.state.mode)

        if (rospy.Time.now() - start_ts).to_sec() > timeout:
            rospy.logwarn('[MAVROS] 等待连接超时 %ds，当前 state=%s', timeout, drone.state)
            return False

        rate.sleep()
    return False


def publish_setpoint_for_duration(drone, pose, duration_s=2.0, hz=20):
    rate = rospy.Rate(hz)
    stop_time = rospy.Time.now() + rospy.Duration(duration_s)
    rospy.loginfo('[SETPOINT] 预热发送 setpoint %.1fs', duration_s)
    while not rospy.is_shutdown() and rospy.Time.now() < stop_time:
        drone.pos_pub.publish(pose)
        rate.sleep()


def wait_for_offboard_and_arm(drone, set_mode_client, arming_client, target_pose, mode='OFFBOARD', timeout=60.0):
    start_ts = rospy.Time.now()
    last_mode_req = rospy.Time.now() - rospy.Duration(5.0)
    last_arm_req = rospy.Time.now() - rospy.Duration(5.0)
    rate = rospy.Rate(20)

    while not rospy.is_shutdown():
        drone.pos_pub.publish(target_pose)

        if drone.state.mode != mode and (rospy.Time.now() - last_mode_req > rospy.Duration(1.0)):
            try:
                resp = set_mode_client(0, mode)
                if resp.mode_sent:
                    rospy.loginfo('[MODE] %s enabled', mode)
                else:
                    rospy.logwarn('[MODE] %s failed', mode)
            except rospy.ServiceException as e:
                rospy.logerr('[MODE] 服务错误: %s', e)
            last_mode_req = rospy.Time.now()

        if drone.state.mode == mode and not drone.state.armed and (rospy.Time.now() - last_arm_req > rospy.Duration(1.0)):
            # 默认条件：仅 system_status 可解锁时尝试arm；超过 10s 强制尝试（兼容厂商异常状态0场景）
            can_arm_cond = drone.state.system_status in [4, 5, 6, 7, 8] or (rospy.Time.now() - start_ts).to_sec() > 10.0

            if can_arm_cond:
                try:
                    arm_resp = arming_client(True)
                    if arm_resp.success:
                        rospy.loginfo('[ARM] 解锁成功')
                    else:
                        rospy.logwarn('[ARM] 解锁失败（重试中），system_status=%s', drone.state.system_status)
                except rospy.ServiceException as e:
                    rospy.logerr('[ARM] 服务错误: %s', e)
                last_arm_req = rospy.Time.now()
            else:
                rospy.logwarn_throttle(2, '[ARM] system_status=%s 不可解锁，等待中（等待时间 %ds）', drone.state.system_status, int((rospy.Time.now() - start_ts).to_sec()))

        if drone.state.mode == mode and drone.state.armed:
            rospy.loginfo('[ARM] OFFBOARD 已开启，已解锁')
            return True

        if (rospy.Time.now() - start_ts).to_sec() > timeout:
            rospy.logerr('[ARM] OFFBOARD/ARM 操作超时 %ds', timeout)
            return False

        rate.sleep()

    return False


def perform_takeoff(drone, target_altitude, allow_error=0.3, timeout_s=80.0):
    """纯算法起飞，基于当前 init_pose + 目标高度。

    不依赖 Home Position，完全通过 local pose 误差判断。
    """
    start_ts = rospy.Time.now()
    rate = rospy.Rate(20)
    stable_count = 0
    required_stable = 40

    if not drone.init_ok:
        rospy.logwarn('[TAKEOFF] 起飞前未初始化位置，等待中...')
        while not rospy.is_shutdown() and not drone.init_ok:
            if (rospy.Time.now() - start_ts).to_sec() > timeout_s:
                rospy.logerr('[TAKEOFF] 等待 init_ok 超时 %ds', timeout_s)
                return False
            rate.sleep()

    target_z = drone.init_pose.pose.position.z + target_altitude
    target_x = drone.init_pose.pose.position.x
    target_y = drone.init_pose.pose.position.y

    rospy.loginfo('[TAKEOFF] 目标点 x=%.3f y=%.3f z=%.3f', target_x, target_y, target_z)

    while not rospy.is_shutdown():
        drone.send_position(target_x, target_y, target_z)

        if drone.pose is not None and drone.init_ok:
            err_x = abs(drone.pose.pose.position.x - target_x)
            err_y = abs(drone.pose.pose.position.y - target_y)
            err_z = abs(drone.pose.pose.position.z - target_z)

            if err_x < allow_error and err_y < allow_error and err_z < allow_error:
                stable_count += 1
                rospy.loginfo_throttle(2, '[TAKEOFF] 稳定计数 %d/%d，误差 x=%.3f y=%.3f z=%.3f',
                                       stable_count, required_stable, err_x, err_y, err_z)
            else:
                stable_count = 0
                rospy.loginfo_throttle(2, '[TAKEOFF] 误差 x=%.3f y=%.3f z=%.3f', err_x, err_y, err_z)

            if stable_count >= required_stable:
                rospy.loginfo('[TAKEOFF] 起飞完成')
                return True

        if (rospy.Time.now() - start_ts).to_sec() > timeout_s:
            rospy.logerr('[TAKEOFF] 起飞超时 %ds，未到达目标', timeout_s)
            return False

        rate.sleep()

    return False


def set_mode_and_arm(set_mode_client, arming_client, mode='OFFBOARD'):
    try:
        set_mode_resp = set_mode_client(0, mode)
        rospy.sleep(1.0)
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

    rospy.loginfo('[INIT] 等待位置初始化...')
    rate = rospy.Rate(20)

    while not rospy.is_shutdown() and not drone.init_ok:
        rate.sleep()

    rospy.loginfo('[INIT] 初始位置已获取')

    # ===== 设置起飞目标点 =====
    target_pose = PoseStamped()
    target_pose.pose.position.x = drone.init_pose.pose.position.x
    target_pose.pose.position.y = drone.init_pose.pose.position.y
    target_pose.pose.position.z = drone.init_pose.pose.position.z + takeoff_altitude

    rospy.loginfo('[TAKEOFF] 目标高度: %.2f', target_pose.pose.position.z)

    # 预热 setpoint 发送，满足 PX4 OFFBOARD 要求
    publish_setpoint_for_duration(drone, target_pose, duration_s=2.0, hz=20)

    if not wait_for_offboard_and_arm(drone, set_mode_client, arming_client, target_pose, mode=mode, timeout=60.0):
        rospy.logerr('[STARTUP] OFFBOARD/ARM 无法完成，退出')
        return

    rospy.loginfo('[TAKEOFF] 已进入 OFFBOARD 且已解锁，开始上升到目标高度')

    # 使用纯算法起飞（不依赖 Home Position）
    if not perform_takeoff(drone, takeoff_altitude, allow_error=allow_error, timeout_s=80.0):
        rospy.logerr('[TAKEOFF] 起飞阶段失败，退出')
        return

    rospy.loginfo('[TAKEOFF] 起飞阶段成功，进入后续流程')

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
