#include "power_manage.h"


float Class_Power_Manager::Calc_Factor(float available, float demand)
{
    if (demand <= 0.01f || demand <= available) return 1.0f;
    float f = available / demand;
    Math_Constrain(&f, 0.0f, 1.0f);
    return f;
}

void Class_Power_Manager::Set_Factor(Class_Motor_GM6020_Kalman *motor, float factor)
{
    if (motor) motor->Set_Power_Factor(factor);
}

void Class_Power_Manager::Set_Factor(Class_Motor_C620_Kalman *motor, float factor)
{
    if (motor) motor->Set_Power_Factor(factor);
}

/**
 * @brief PD buffer控制 — D项感知buffer下降速度, 提前收紧防超调
 */
void Class_Power_Manager::Control(float limit_w, float buffer_j,
                 Class_Motor_GM6020_Kalman *motor_6020_1,
                 Class_Motor_GM6020_Kalman *motor_6020_2,
                 Class_Motor_C620_Kalman  *motor_3508_1,
                 Class_Motor_C620_Kalman  *motor_3508_2)
{
    // ---- 1. 统计预测功耗 ----
    float pred_6020 = 0.0f, pred_3508 = 0.0f;
    float total_neg = 0.0f;

    float arr[4];
    arr[0] = motor_6020_1 ? motor_6020_1->Get_Power_Estimate() : 0.0f;
    arr[1] = motor_6020_2 ? motor_6020_2->Get_Power_Estimate() : 0.0f;
    arr[2] = motor_3508_1 ? motor_3508_1->Get_Power_Estimate() : 0.0f;
    arr[3] = motor_3508_2 ? motor_3508_2->Get_Power_Estimate() : 0.0f;

    for (int i = 0; i < 4; i++) {
        if (arr[i] > 0.0f) {
            if (i < 2) pred_6020 += arr[i]; else pred_3508 += arr[i];
        } else {
            total_neg += -arr[i];
        }
    }

    // ---- 2. PD buffer补偿: P跟踪水平 + D感知速率 ----
    float error = buffer_j - config.Buffer_Critical_Level;
    float derror = error - prev_error;
    prev_error = error;

    float buffer_payback = config.Buffer_Kp * error + config.Buffer_Kd * derror;
    Math_Constrain(&buffer_payback, -20.0f, 20.0f);

    // ---- 3. 可用功率 ----
    float available = limit_w + total_neg + buffer_payback - config.Safe_Reserve_Power;
    if (available < 10.0f) available = 10.0f;

    // ---- 4. 优先级分配 ----
    float f_6020 = 1.0f, f_3508 = 1.0f;
    float pred_total = pred_6020 + pred_3508;

    if (pred_total > available) {
        if (pred_6020 >= available) {
            f_6020 = Calc_Factor(available, pred_6020);
            f_3508 = 0.0f;
        } else {
            f_6020 = 1.0f;
            f_3508 = Calc_Factor(available - pred_6020, pred_3508);
        }
    }

    // ---- 5. 下发 ----
    Set_Factor(motor_6020_1, f_6020);
    Set_Factor(motor_6020_2, f_6020);
    Set_Factor(motor_3508_1, f_3508);
    Set_Factor(motor_3508_2, f_3508);
}
