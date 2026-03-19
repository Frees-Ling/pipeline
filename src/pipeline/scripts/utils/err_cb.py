import rospy

from mavros_msgs.msg import StatusText

class Error_log:
    """
    **错误类型解析**                    
    需要满足的起飞条件                              
    1. 飞机初始化完成                
    系统不可以处于 `INITIALISING` `CALIBRATING` `BOOT`   
    否则会处于`Arming denied: system not ready`                            
    2. IMU正常                          
    否则报错`PreArm: Gyro not healthy`              
    3. 油门最低（RC）模式               
    否则`Arming denied: throttle too high`              
    4. 电池健康                        
    否则`Arming denied: battery low`              
    5. EKF正常                  
    否则`Arming denied: EKF not ready`              
    6. 没有FailSafe             

    注意：此类保存最后一条 statustext，供系统诊断使用。
    """

    last_status_text = None

    def __init__(self):
        pass
         
    @staticmethod
    def handle_statustext(msg):
        """
        **Home Position Error**    
        AUTO.MISSION            
        AUTO.LOITER             
        AUTO.RTL                
        AUTO.TAKEOFF            
        AUTO.LAND       
                                
        **OFFBOARD**         
        """
        text = msg.text
        Error_log.last_status_text = text
        rospy.loginfo(f"[PX4] {text}")

        if "home position" in text:
            rospy.logwarn("[ERROR] Home Position Missing")

        elif "FCU" in text:
            rospy.logwarn("[ERROR] 飞控未连接")

        elif "battery" in text:
            rospy.logwarn("[ERROR] 电池异常")

        elif "EKF" in text:
            rospy.logwarn("[ERROR] EKF 未准备好")