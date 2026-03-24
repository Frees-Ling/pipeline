<div align="center">
    <p>
        <img src="https://vip.123pan.cn/1816365004/ymjew503t0l000dclkxjukzs1piz3mtpDIYPAqDzAIaOAcxvDdawDO==.png">
    </p>
</div>

# 管道巡检无人机(介意勿拍！！！)
> 本项目由`斗不赢地主`团队开发，主要用于管道巡检无人机的控制和管理。项目包含了无人机的飞行控制、数据采集、图像处理等功能模块，旨在提高管道巡检的效率和安全性。

## 一些注意事项
1. 在每次使用代码前请先        
`git pull`<br>
随后在按照自己的需求运行相关命令
2. 本仓库为私有仓库，除了有查看权限用户其他均为不可见，如有需求，请联系`freesling496@gmail.com`获取权限
---
# CONTENT
- [仓库目录简介](#仓库目录简介)
- [摄像头启动方法](#摄像头启动方法)
- [使用MAVLink进行无人机起飞](#使用mavlink进行无人机起飞)
- [测试代码方法](#测试代码方法)
- [测试反馈](#测试反馈)
- [无人机基本逻辑](#无人机基本逻辑)

## 仓库目录简介
- `docs`为团队飞书文档拷贝版本
- `src` `devel` `build` 均为ROS需求文件夹
- `start`为展示网页代码文件夹

## 摄像头启动方法           
### 主机端
进入`src/pipeline/scripts/`文件夹       
打开`vedio_serive.py`文件，即可启用主机摄像头并推流
## 客户端
进入`src/pipeline/scripts/vedio_test/`文件夹        
打开`vedio_client.py`文件，即可在客户端接受推流
## 网页展示
等待上述步骤完成，打开`start`文件夹，运行网页即可展示视频流

## 使用MAVLink进行无人机起飞
目前我们尝试使用MAVSDK进行无人机起飞                
相关代码执行文件在`/start/MAVSDK`目录下                     
`health.py`是系统健康测试文件，可以输出无人机系统当前状态                         
`test1.py`是无人机起飞文件，可以直接控制无人机起飞状态                      
> Notice:               
> 系统健康检查不通过，电机Arm无法解锁               

## 测试代码方法
开启多个终端，分别输入以下指令<br>
`catkin_make`            
`roslaunch mavros px4.launch `<br>
`rostopic echo /mavros/state`<br>
`source devel/setup.bash`               
> 由于不同的硬件之间都不一样，所以需要重新构建编译和进目录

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
