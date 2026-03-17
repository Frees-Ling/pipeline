import rospy

from mavros_msgs.msg import PositionTarget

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
    yaw_set.yaw_rate = 0.135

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
    yaw_pub = rospy.Publisher(
    "/mavros/setpoint_raw/local",
    PositionTarget,
    queue_size=10
    )
    yaw_pub.publish(yaw_set)