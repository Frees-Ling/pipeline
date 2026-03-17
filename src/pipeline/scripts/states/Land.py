import rospy
import math

from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode
from smach import State as SmachState

class Land(SmachState):
    """
    StateMachine.add(               
    'LAND',                 
    Land(set_mode_client),              
    transitions={               
        'success': 'END',               
        'fail': 'END'   # 或者回退状态                  
    }                   
)                       
    """
    def __init__(self, set_mode_client):
        SmachState.__init__(self, outcomes=['success', 'fail'])
        self.set_mode_client = set_mode_client

    def execute(self, userdata):
        rospy.loginfo("Executing state LAND")

        try:
            response = self.set_mode_client(0, "AUTO.LAND")

            if response.mode_sent:
                rospy.loginfo("Landing command sent.")
                return "success"
            else:
                rospy.logwarn("Landing command rejected.")
                return "fail"

        except rospy.ServiceException as e:
            rospy.logerr(f"Landing failed: {e}")
            return "fail"