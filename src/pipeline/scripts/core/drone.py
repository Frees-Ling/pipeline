import rospy

from mavros_msgs.msg import State
from mavros_msgs.msg import PositionTarget
from mavros_msgs.msg import ExtendedState
from mavros_msgs.msg import HomePosition

from geometry_msgs.msg import PoseStamped

class Drone:
    def __init__(self):

        self.state = State()
        self.pose = PoseStamped()
        self.init_pose = PoseStamped()
        self.init_ok = False
        self.extended_state = ExtendedState()
        self.home_position = None

        # Publisher
        self.pos_pub = rospy.Publisher(
            "mavros/setpoint_position/local",
            PoseStamped,
            queue_size=10
        )

        self.vel_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local",
            PositionTarget,
            queue_size=10
        )

        # Subscriber
        rospy.Subscriber("mavros/state", State, self.state_cb)
        rospy.Subscriber("mavros/local_position/pose", PoseStamped, self.pose_cb)
        rospy.Subscriber("mavros/extended_state", ExtendedState, self.extended_state_cb)
        rospy.Subscriber("mavros/global_position/home", HomePosition, self.home_cb)

    def state_cb(self, msg):
        self.state = msg
        rospy.logdebug('[DRONE] state connected=%s mode=%s armed=%s system_status=%s',
                       msg.connected, msg.mode, msg.armed, msg.system_status)

    def pose_cb(self, msg):
        self.pose = msg

        if not self.init_ok:
            self.init_pose = msg
            self.init_ok = True
            rospy.loginfo('初始位置已记录')

    def extended_state_cb(self, msg):
        self.extended_state = msg

    def home_cb(self, msg):
        self.home_position = msg

        if not self.init_ok:
            self.init_pose = msg
            self.init_ok = True
            rospy.loginfo("初始位置已记录")

    # ===== 控制接口 =====
    def send_position(self, x, y, z):
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        self.pos_pub.publish(pose)

    def send_velocity(self, vx, vy, vz):
        msg = PositionTarget()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_PX |
            PositionTarget.IGNORE_PY |
            PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW
        )
        msg.velocity.x = vx
        msg.velocity.y = vy
        msg.velocity.z = vz
        msg.header.stamp = rospy.Time.now()
        self.vel_pub.publish(msg)