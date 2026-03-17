import math
import tf.transformations as tft
from geometry_msgs.msg import Quaternion

# 创建四元数
def create_quaternion_from_yaw(yaw_degrees):
    """
    根据偏航角生成 geometry_msgs/Quaternion
    :param yaw_degrees: 偏航角，单位为度
    :return: geometry_msgs/Quaternion
    """
    yaw_radians = math.radians(yaw_degrees)

    # roll = pitch = 0
    q_list = tft.quaternion_from_euler(0, 0, yaw_radians)  # roll = 0, pitch = 0, yaw = yaw_radians

    quat_msg = Quaternion()
    quat_msg.x = q_list[0]
    quat_msg.y = q_list[1]
    quat_msg.z = q_list[2]
    quat_msg.w = q_list[3]

    return quat_msg