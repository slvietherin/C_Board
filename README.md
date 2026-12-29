

#### 介绍
26步兵代码

#### 软件架构
- **`Core/`**：STM32 CubeMX 生成的外设初始化和中断入口
- **`Development_Layer/`**
    - **`Driver/`**：HAL 外设驱动封装
    - **`External_Device/`**：电机、IMU、裁判系统、通信模块
    - **`Function_Class/`**：PID、斜坡、定时器、FSM 等通用组件
    - **`Robot_Control/`**：底盘运动学、动力学及控制算法
    - **`Task/`**：周期调度和回调分发
    - **`User_Debug/`**：串口调试和数据绘图


#### 使用说明

使用dji robomaster C型开发板





