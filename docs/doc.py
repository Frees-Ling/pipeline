# 参考资料：
# 读取无人机位置
import rospy
from geometry_msgs.msg import PoseStamped

current_x = 0
current_y = 0
current_z = 0

def pose_callback(msg):
    global current_x, current_y, current_z

    current_x = msg.pose.position.x
    current_y = msg.pose.position.y
    current_z = msg.pose.position.z

rospy.init_node("sensor_reader")

rospy.Subscriber(
    "/mavros/local_position/pose",
    PoseStamped,
    pose_callback
)

rospy.spin()

# IMU
from sensor_msgs.msg import Imu

def imu_callback(msg):
    ax = msg.linear_acceleration.x
    ay = msg.linear_acceleration.y
    az = msg.linear_acceleration.z

    gx = msg.angular_velocity.x
    
# V
from geometry_msgs.msg import TwistStamped

def vel_callback(msg):
    vx = msg.twist.linear.x
    vy = msg.twist.linear.y
    vz = msg.twist.linear.z
    
# rostopic list
# rostopic echo /mavros/local_position/pose
# rostopic type /mavros/local_position/pose
# rosmsg show geometry_msgs/PoseStamped

# /usb_cam/image_raw
# /mavros/px4flow/optical_flow_rad