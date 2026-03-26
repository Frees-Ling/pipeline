import rospy
import math
from threading import Lock
from geometry_msgs.msg import PoseStamped
from smach import State as SmachState

class TakeOff(SmachState):
    """
    传参（举例）                    
    smach_takeoff = TakeOff(                
    altitude=ALITITUDE_TAKEOFF,             
    allow_error=ALLOW_ERROR,                    
    mav_info=current_mav_info,              
    init_pose=init_position_take_off,               
    pub=local_pub                   
)
    """
    def __init__(self, altitude, allow_error, mav_info, init_pose, pub):
        SmachState.__init__(self, outcomes=['success','fail'])
        
        self.altitude = altitude
        self.allow_error = allow_error
        self.init_position = init_pose  # 改名匹配 execute
        self.local_pub = pub
        self.current_pose = PoseStamped()
        self.lock = Lock()
        
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.pose_cb)
        
    def pose_cb(self, msg):
        with self.lock:
            self.current_pose = msg
    
    def execute(self, userdata):
        rospy.loginfo("Executing state TAKEOFF")
        print("TAKEOFF 起飞 ", self.altitude)

        rate = rospy.Rate(20.0)
        tick = 0
        target_pose = PoseStamped()

        timeout = rospy.Time.now() + rospy.Duration(10)

        while not rospy.is_shutdown():

            target_pose.pose.position.x = self.init_position.pose.position.x
            target_pose.pose.position.y = self.init_position.pose.position.y
            target_pose.pose.position.z = (
                self.init_position.pose.position.z + self.altitude
            )

            target_z = target_pose.pose.position.z  # 定义 target_z
            self.local_pub.publish(target_pose)

            # 当前高度
            with self.lock:
                current_z = self.current_pose.pose.position.z
                current_x = self.current_pose.pose.position.x
                current_y = self.current_pose.pose.position.y

            rospy.loginfo_throttle(1,
                f"[TAKEOFF] 当前z={current_z:.2f}, 目标z={target_z:.2f}"
            )

            # 判断是否到达
            if (abs(current_x - target_pose.pose.position.x) < self.allow_error and
                abs(current_y - target_pose.pose.position.y) < self.allow_error and
                abs(current_z - target_z) < self.allow_error):

                tick += 1
                rospy.loginfo("TAKEOFF count: %d" % tick)

            else:
                tick = 0

            if tick >= 20:
                rospy.loginfo("TAKEOFF stable. -> FORWARD")
                print("TAKEOFF stable. -> FORWARD")
                return "success"

            # rospy.Time.now() > timeout
            if not rospy.Time.now():
                rospy.logerr("TAKEOFF 超时失败")
                return "fail"

            rate.sleep()