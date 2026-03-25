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

    **一些模式的要求**      
    ### PX4手动模式                                    
    MANUAL          
    IMU正常  RC存在  油门最低                  
    STABILIZED                  
    IMU正常  姿态估计稳定               
    ARCO        
    IMU   角速度估计              
    RATTITUDE           
    小角度 → Stabilized                 
    大角度 → Acro                       
    ### PX4半自动模式（不要求GPS）           
    ALTCTL                  
    IMU  气压计  高度估计             
    POSCTL                  
    **必须要`local position estimate`**             
    ### PX4自动模式                 
    AUTO.MISSION                
    任务存在   GPS定位     home position   EKF稳定               
    AUTO.LOITER            
    GPS定位   home position                        
    AUTO.RTL             
    home position  GPS              
    AUTO.TAKEOFF            
    GPS   home position                           
    AUTO.LAND         
    高度估计                                      
    ### PX4外部控制模式 **OFFBOARD**             
    必须要有Home Position                  
    """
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
        rospy.loginfo(f"[PX4] {text}")

        if "home position" in text:
            rospy.logwarn("[ERROR] Home Position Missing")

        elif "FCU" in text:
            rospy.logwarn("[ERROR] 飞控未连接")

        elif "battery" in text:
            rospy.logwarn("[ERROR] 电池异常")

        elif "EKF" in text:
            rospy.logwarn("[ERROR] EKF 未准备好")