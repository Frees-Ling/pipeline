# 管道巡检无人机
> 本项目由`斗不赢地主`团队开发，主要用于管道巡检无人机的控制和管理。项目包含了无人机的飞行控制、数据采集、图像处理等功能模块，旨在提高管道巡检的效率和安全性。

## 测试代码方法
开启多个终端，分别输入以下指令<br>
`roslaunch mavros px4.launch `<br>
`rostopic echo /mavros/state`<br>
`rosrun pipeline xxx.py`<br>
> xxx is test file

## 测试反馈
- 错误输出（纯文字）
- 状态日志
- 日志输出
- 实际效果

## 无人机基本逻辑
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
- MANUAL          
`IMU正常  RC存在  油门最低  `              
- STABILIZED                  
`IMU正常  姿态估计稳定  `             
- ARCO        
`IMU   角速度估计`              
- RATTITUDE           
`小角度 → Stabilized`                 
`大角度 → Acro`                       
### PX4半自动模式（不要求GPS）           
- ALTCTL                  
`IMU  气压计  高度估计`             
- POSCTL                  
**必须要local position estimate**             
### PX4自动模式                 
- AUTO.MISSION                
`任务存在   GPS定位     home position   EKF稳定`               
- AUTO.LOITER            
`GPS定位   home position`                        
- AUTO.RTL             
`home position  GPS`              
- AUTO.TAKEOFF            
`GPS   home position`                           
- AUTO.LAND         
`高度估计`                                      
- ### PX4外部控制模式 **OFFBOARD**             
必须要有Home Position