import rospy
import math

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
        self.current_mav_info = mav_info
        self.init_position = init_pose
        self.local_pub = pub
    
    def execute(self, userdata):
        rospy.loginfo("Executing state TAKEOFF")
        print("TAKEOFF 起飞 ", self.altitude)
        rate = rospy.Rate(20.0) #HZ
        tick = 0
        target_pose = PoseStamped()
        timeout = rospy.Time.now() + rospy.Duration(10)

        while not rospy.is_shutdown():
            # set target position for takeoff
            target_pose.pose.position.x = self.init_position.pose.position.x
            target_pose.pose.position.y = self.init_position.pose.position.y
            target_pose.pose.position.z = (
                self.init_position.pose.position.z + self.altitude
            )
            
            self.local_pub.publish(target_pose)

            # check if current position is close enough to target position
            if (abs(self.current_mav_info.pose.position.x - target_pose.pose.position.x) < self.allow_error and
                abs(self.current_mav_info.pose.position.y - target_pose.pose.position.y) < self.allow_error and
                abs(self.current_mav_info.pose.position.z - target_pose.pose.position.z) < self.allow_error):
                tick += 1
                rospy.loginfo("TAKEOFF count: %d" % tick)
                rospy.loginfo("无人机已达到起飞高度，进入 FORWARD 状态")
                print("无人机已达到起飞高度，进入 FORWARD 状态")
            else:
                tick = 0

            if tick >= 20:
                rospy.loginfo("TAKEOFF stable. -> FORWARD")
                print("TAKEOFF stable. -> FORWARD")
                return "success"
            
            if rospy.Time.now() > timeout:
                rospy.logerr("TAKEOFF 超时失败")
                return "fail"
            
            rate.sleep()