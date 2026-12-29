#ifndef POWER_MANAGE_H
#define POWER_MANAGE_H

#include "User_debug_config.h"
#include "chassis_motor.h"

struct Config {
    float Safe_Reserve_Power = 3.0f;     // 安全预留功率(W)
    float Buffer_Critical_Level = 20.0f; // 缓冲能量目标值(J)
    float Buffer_Kp = 0.6f;              // P增益
    float Buffer_Kd = 0.3f;              // D增益: 感知buffer下降速度, 提前收紧
};

class Class_Power_Manager {
public:
    Config config;

    void Control(float limit_w, float buffer_j,
                 Class_Motor_GM6020_Kalman *motor_6020_1,
                 Class_Motor_GM6020_Kalman *motor_6020_2,
                 Class_Motor_C620_Kalman  *motor_3508_1,
                 Class_Motor_C620_Kalman  *motor_3508_2);

private:
    static float Calc_Factor(float available, float demand);
    static void Set_Factor(Class_Motor_GM6020_Kalman *motor, float factor);
    static void Set_Factor(Class_Motor_C620_Kalman  *motor, float factor);

    float prev_error = 0.0f;
};

#endif
