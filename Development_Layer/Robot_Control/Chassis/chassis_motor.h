

#ifndef C_BOARD_CHASSIS_MOTOR_H
#define C_BOARD_CHASSIS_MOTOR_H

#include "filter.h"
#include "motor_dji.h"


/**
 * @brief 傅里叶滤波版 C620 电机
 */
template <uint32_t Order = 10>
class Class_Motor_C620_Fourier : public Class_Motor_DJI_C620
{
public:
  virtual void Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method =
                        Motor_DJI_Control_Method_OMEGA,
                    float __Gearbox_Rate = 3591.0f / 187.0f,
                    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                        Motor_DJI_Power_Limit_Status_DISABLE,
                    float __Current_Max = 16384);


  Class_Filter_Fourier<Order> Filter_Omega;

  float after_filter_omega = 0.0f;

  virtual  void RTOS_Calculate_Callback() ;

  virtual void RTOS_Power_Limit_After_Calculate_Callback();

  virtual  inline float Get_Now_Omega();

  inline float Get_Real_Omega();

  inline float Get_Raw_Omega();


protected:
  void Filter_Omega_Process();

  virtual void PID_Calculate();

  virtual void Power_Limit_Calculate();

};

/**
 * @brief Kalman 滤波版 C620 电机
 */
class Class_Motor_C620_Kalman : public Class_Motor_DJI_C620
{
public:
  virtual void Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method =
                        Motor_DJI_Control_Method_OMEGA,
                    float __Gearbox_Rate = 3591.0f / 187.0f,
                    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                        Motor_DJI_Power_Limit_Status_DISABLE,
                    float __Current_Max = 16384);

  Class_Filter_Kalman Filter_Omega;

  float after_filter_omega = 0.0f;

  virtual void RTOS_Calculate_Callback();

  virtual void RTOS_Power_Limit_After_Calculate_Callback();

  virtual float Get_Now_Omega();

  inline float Get_Real_Omega();


protected:

  void Filter_Omega_Process();

  virtual void PID_Calculate();

  virtual void Power_Limit_Calculate();
};

/**
 * @brief 傅里叶滑窗滤波版 GM6020 电机
 */
class Class_Motor_GM6020_Fourier : public Class_Motor_DJI_GM6020
{
public:
  virtual void Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method =
                        Motor_DJI_Control_Method_ANGLE,
                    int32_t __Encoder_Offset = 0,
                    Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version =
                        Motor_DJI_GM6020_Driver_Version_DEFAULT,
                    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                        Motor_DJI_Power_Limit_Status_DISABLE,
                    float __Voltage_Max = 25000.0f,
                    float __Current_Max = 16384.0f);

  Class_Filter_Fourier<10> Filter_Omega;

  virtual void RTOS_Calculate_Callback();

  virtual void RTOS_Power_Limit_After_Calculate_Callback();

  virtual inline float Get_Now_Omega();

  inline float Get_Real_Omega();

protected:
  void Filter_Omega_Process();

  virtual void PID_Calculate();

  virtual void Power_Limit_Calculate();

  float After_Filter_Omega = 0.0f;
};

/**
 * @brief Kalman 滤波版 GM6020 电机
 */
class Class_Motor_GM6020_Kalman : public Class_Motor_DJI_GM6020
{
public:
  virtual void Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method =
                        Motor_DJI_Control_Method_ANGLE,
                    int32_t __Encoder_Offset = 0,
                    Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version =
                        Motor_DJI_GM6020_Driver_Version_DEFAULT,
                    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status =
                        Motor_DJI_Power_Limit_Status_DISABLE,
                    float __Voltage_Max = 25000.0f,
                    float __Current_Max = 16384.0f);

  virtual void RTOS_Calculate_Callback();

  virtual void RTOS_Power_Limit_After_Calculate_Callback();

  virtual inline float Get_Now_Omega();

  inline float Get_Real_Omega();

protected:
  void Filter_Omega_Process();

  virtual void PID_Calculate();

  virtual void Power_Limit_Calculate();

  Class_Filter_Kalman Filter_Omega;

  float After_Filter_Omega = 0.0f;
};

/* ========== 模板实现 ========== */


template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, float __Gearbox_Rate, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Current_Max) {
  Class_Motor_DJI_C620::Init(hdcan, __CAN_Rx_ID, __Motor_DJI_Control_Method, __Gearbox_Rate, __Power_Limit_Status, __Current_Max);

  // 滤波器初始化
  Filter_Omega.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 5.0f, 500.0f, 500.0f);
}
/**
 * @brief 角速度滤波处理
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::Filter_Omega_Process()
{

  Filter_Omega.Set_Now(Rx_Data.Now_Omega);
  Filter_Omega.Filter_Calculate();
}

/**
 * @brief RTOS计算回调函数，周期性调用
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::RTOS_Calculate_Callback()
{
  this->Filter_Omega_Process();
  after_filter_omega = Filter_Omega.Get_Out();

  PID_Calculate();

  float tmp_value = Target_Current + Feedforward_Current;
  Out = tmp_value * Current_To_Out;
  Math_Constrain(&Out, -Current_Max, Current_Max);

  // 计算功率估计值（使用未减速的原始角速度，与 motor_dji 库模板一致）
  Power_Estimate =
      power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current,
                      after_filter_omega * Gearbox_Rate);

  Output();

  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE) {
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
  }
}


/**
 * @brief PID计算
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::PID_Calculate()
{
  switch (Motor_DJI_Control_Method) {
  case (Motor_DJI_Control_Method_CURRENT): {
    break;
  }
  case (Motor_DJI_Control_Method_OMEGA): {
    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(after_filter_omega);
    PID_Omega.PID_Process();

    Target_Current = PID_Omega.Get_Out();

    break;
  }
  case (Motor_DJI_Control_Method_ANGLE): {
    PID_Angle.Set_Target(Target_Angle);
    PID_Angle.Set_Now(Rx_Data.Now_Angle);
    PID_Angle.PID_Process();

    Target_Omega = PID_Angle.Get_Out();

    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(after_filter_omega);
    PID_Omega.PID_Process();

    Target_Current = PID_Omega.Get_Out();

    break;
  }
  default: {
    Target_Current = 0.0f;

    break;
  }
  }
}



/**
 * @brief 获取当前角速度（已减速）
 *
 * @return float 当前角速度
 */
template <uint32_t Order>
inline float Class_Motor_C620_Fourier<Order>::Get_Now_Omega() {
    return after_filter_omega;
  }

/**
 * @brief 获取实际角速度（未滤波）
 *
 * @return float 实际角速度
 */
template <uint32_t Order>
inline float Class_Motor_C620_Fourier<Order>::Get_Real_Omega() {
    return Rx_Data.Now_Omega;
  }

/**
 * @brief 获取原始角速度（未减速，未滤波）
 *
 * @return float 原始角速度 (rad/s)
 */
template <uint32_t Order>
inline float Class_Motor_C620_Fourier<Order>::Get_Raw_Omega() {
    return after_filter_omega / Gearbox_Rate;
  }

/**
 * @brief 功率限制控制（使用滤波后的角速度）
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::Power_Limit_Calculate()
{
    if (Power_Estimate > 0.0f)
    {
        if (Power_Factor >= 1.0f)
        {
            // 无需功率控制
        }
        else
        {
            // 需要功率控制，使用滤波后的角速度
            float motor_omega = after_filter_omega * Gearbox_Rate;
            // 根据功率估计公式解一元二次方程求电流值
            float a = Power_K_2;
            float b = Power_K_0 * motor_omega;
            float c = Power_A + Power_K_1 * motor_omega * motor_omega - Power_Factor * Power_Estimate;
            float delta, h;
            delta = b * b - 4.0f * a * c;
            if (delta < 0.0f)
            {
                // 无解
                Target_Current = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 两个潜在的可行电流值, 取绝对值最小的那个
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((Target_Current > 0.0f && result_1 > 0.0f) || (Target_Current < 0.0f && result_1 < 0.0f))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
                else
                {
                    if (fabsf(result_1) < fabsf(result_2))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
            }
        }
    }
}

/**
 * @brief TIM定时器中断功率控制善后计算回调函数（使用滤波后的角速度）
 *
 */
template <uint32_t Order>
void Class_Motor_C620_Fourier<Order>::RTOS_Power_Limit_After_Calculate_Callback()
{
    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Calculate();
    }

    Out = Target_Current * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);

    Output();

    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

inline float Class_Motor_GM6020_Fourier::Get_Now_Omega() {
  return After_Filter_Omega;
}

inline float Class_Motor_GM6020_Fourier::Get_Real_Omega() {
  return Rx_Data.Now_Omega;
}

inline float Class_Motor_GM6020_Kalman::Get_Now_Omega() {
  return After_Filter_Omega;
}

inline float Class_Motor_GM6020_Kalman::Get_Real_Omega() {
  return Rx_Data.Now_Omega;
}



#endif //C_BOARD_CHASSIS_MOTOR_H
