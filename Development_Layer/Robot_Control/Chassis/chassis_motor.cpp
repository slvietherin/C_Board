

#include "chassis_motor.h"

void Class_Motor_C620_Kalman::Init(CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
                                   Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method,
                                   float __Gearbox_Rate,
                                   Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status,
                                   float __Current_Max) {
  Class_Motor_DJI_C620::Init(hdcan, __CAN_Rx_ID, __Motor_DJI_Control_Method, __Gearbox_Rate,
                             __Power_Limit_Status, __Current_Max);

  Filter_Omega.Init(0.01f, 2.0f, 1.0f, 0.0f);
}

void Class_Motor_C620_Kalman::Filter_Omega_Process() {
  Filter_Omega.Set_Measurement(Rx_Data.Now_Omega);
  Filter_Omega.Filter_Calculate_Adaptive(0.001f, 1.5f);
}

void Class_Motor_C620_Kalman::RTOS_Calculate_Callback() {
  Filter_Omega_Process();
  after_filter_omega = Filter_Omega.Get_Out();

  PID_Calculate();

  float tmp_value =   Target_Current + Feedforward_Current;
  Out = tmp_value * Current_To_Out;
  Math_Constrain(&Out, -Current_Max, Current_Max);

  Power_Estimate =
      power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current,
                      after_filter_omega * Gearbox_Rate);

  Output();

  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE) {
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
  }
}

void Class_Motor_C620_Kalman::PID_Calculate() {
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

inline float Class_Motor_C620_Kalman::Get_Now_Omega() {
  return after_filter_omega;
}

inline float Class_Motor_C620_Kalman::Get_Real_Omega() {
  return Rx_Data.Now_Omega;
}


void Class_Motor_C620_Kalman::Power_Limit_Calculate() {
  if (Power_Estimate > 0.0f && Power_Factor < 1.0f) {
    float motor_omega = after_filter_omega * Gearbox_Rate;
    float a = Power_K_2;
    float b = Power_K_0 * motor_omega;
    float c = Power_A + Power_K_1 * motor_omega * motor_omega - Power_Factor * Power_Estimate;
    float delta = b * b - 4.0f * a * c;
    float h = 0.0f;

    if (delta < 0.0f) {
      Target_Current = 0.0f;
    } else {
      arm_sqrt_f32(delta, &h);
      float result_1 = (-b + h) / (2.0f * a);
      float result_2 = (-b - h) / (2.0f * a);

      if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f)) {
        if ((Target_Current > 0.0f && result_1 > 0.0f) ||
            (Target_Current < 0.0f && result_1 < 0.0f)) {
          Target_Current = result_1;
        } else {
          Target_Current = result_2;
        }
      } else if (fabsf(result_1) < fabsf(result_2)) {
        Target_Current = result_1;
      } else {
        Target_Current = result_2;
      }
    }
  }
}

void Class_Motor_C620_Kalman::RTOS_Power_Limit_After_Calculate_Callback() {
  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE) {
    Power_Limit_Calculate();
  }

  Out = Target_Current * Current_To_Out;
  Math_Constrain(&Out, -Current_Max, Current_Max);

  Output();

  Feedforward_Current = 0.0f;
  Feedforward_Omega = 0.0f;
}

void Class_Motor_GM6020_Kalman::Init(
    CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method,
    int32_t __Encoder_Offset,
    Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version,
    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status,
    float __Voltage_Max, float __Current_Max) {
  Class_Motor_DJI_GM6020::Init(hdcan, __CAN_Rx_ID,
                               __Motor_DJI_Control_Method, __Encoder_Offset,
                               __Drive_Version, __Power_Limit_Status,
                               __Voltage_Max, __Current_Max);

  Filter_Omega.Init(0.01f, 2.0f, 1.0f, 0.0f);
  After_Filter_Omega = 0.0f;
}

void Class_Motor_GM6020_Kalman::Filter_Omega_Process() {
  Filter_Omega.Set_Measurement(Rx_Data.Now_Omega);
  Filter_Omega.Filter_Calculate_Adaptive(0.001f, 1.0f);
  After_Filter_Omega = Filter_Omega.Get_Out();
}

void Class_Motor_GM6020_Kalman::RTOS_Calculate_Callback() {
  Filter_Omega_Process();
  PID_Calculate();

  if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
    float tmp_value = Target_Voltage + Feedforward_Voltage;
    Out = tmp_value * Voltage_To_Out;
    Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
  } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);
  }

  Power_Estimate =
      power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current,
                      After_Filter_Omega);

  Output();

  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE) {
    Feedforward_Voltage = 0.0f;
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
  }
}

void Class_Motor_GM6020_Kalman::PID_Calculate() {
  switch (Motor_DJI_Control_Method) {
  case (Motor_DJI_Control_Method_VOLTAGE): {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Voltage = 0.0f;
      Target_Current = 0.0f;
    }
    break;
  }
  case (Motor_DJI_Control_Method_CURRENT): {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      PID_Current.Set_Target(Target_Current + Feedforward_Current);
      PID_Current.Set_Now(Rx_Data.Now_Current);
      PID_Current.PID_Process();

      Target_Voltage = PID_Current.Get_Out();
    }
    break;
  }
  case (Motor_DJI_Control_Method_OMEGA): {
    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(After_Filter_Omega);
    PID_Omega.PID_Process();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = PID_Omega.Get_Out();
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = PID_Omega.Get_Out();
    }
    break;
  }
  case (Motor_DJI_Control_Method_ANGLE): {
    PID_Angle.Set_Target(Target_Angle);
    PID_Angle.Set_Now(Rx_Data.Now_Angle);
    PID_Angle.PID_Process();

    Target_Omega = PID_Angle.Get_Out();

    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(After_Filter_Omega);
    PID_Omega.PID_Process();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = PID_Omega.Get_Out();
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = PID_Omega.Get_Out();
    }
    break;
  }
  default: {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = 0.0f;
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = 0.0f;
    }
    break;
  }
  }
}

void Class_Motor_GM6020_Kalman::Power_Limit_Calculate() {
  if (Power_Estimate > 0.0f && Power_Factor < 1.0f) {
    float a = Power_K_2;
    float b = Power_K_0 * After_Filter_Omega;
    float c = Power_A + Power_K_1 * After_Filter_Omega * After_Filter_Omega -
              Power_Factor * Power_Estimate;
    float delta = b * b - 4.0f * a * c;
    float h = 0.0f;

    if (delta < 0.0f) {
      Target_Current = 0.0f;
    } else {
      arm_sqrt_f32(delta, &h);
      float result_1 = (-b + h) / (2.0f * a);
      float result_2 = (-b - h) / (2.0f * a);

      if ((result_1 > 0.0f && result_2 < 0.0f) ||
          (result_1 < 0.0f && result_2 > 0.0f)) {
        if ((Target_Current > 0.0f && result_1 > 0.0f) ||
            (Target_Current < 0.0f && result_1 < 0.0f)) {
          Target_Current = result_1;
        } else {
          Target_Current = result_2;
        }
      } else if (fabsf(result_1) < fabsf(result_2)) {
        Target_Current = result_1;
      } else {
        Target_Current = result_2;
      }
    }
  }
}

void Class_Motor_GM6020_Kalman::RTOS_Power_Limit_After_Calculate_Callback() {
  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE) {
    Power_Limit_Calculate();
  }

  if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
    float tmp_value = Target_Voltage + Feedforward_Voltage;
    Out = tmp_value * Voltage_To_Out;
    Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
  } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);
  }

  Output();

  Feedforward_Voltage = 0.0f;
  Feedforward_Current = 0.0f;
  Feedforward_Omega = 0.0f;
}

void Class_Motor_GM6020_Fourier::Init(
    CAN_HandleTypeDef *hdcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
    Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method,
    int32_t __Encoder_Offset,
    Enum_Motor_DJI_GM6020_Driver_Version __Drive_Version,
    Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status,
    float __Voltage_Max, float __Current_Max) {
  Class_Motor_DJI_GM6020::Init(hdcan, __CAN_Rx_ID,
                               __Motor_DJI_Control_Method, __Encoder_Offset,
                               __Drive_Version, __Power_Limit_Status,
                               __Voltage_Max, __Current_Max);

  Filter_Omega.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 4.0f, 500.0f, 500.0f);
  After_Filter_Omega = 0.0f;
}

void Class_Motor_GM6020_Fourier::Filter_Omega_Process() {
  Filter_Omega.Set_Now(Rx_Data.Now_Omega);
  Filter_Omega.Filter_Calculate();
  After_Filter_Omega = Filter_Omega.Get_Out();
}

void Class_Motor_GM6020_Fourier::RTOS_Calculate_Callback() {
  //速度滤波计算
  Filter_Omega_Process();
  PID_Calculate();

  if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
    float tmp_value = Target_Voltage + Feedforward_Voltage;
    Out = tmp_value * Voltage_To_Out;
    Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
  } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);
  }

  Power_Estimate =
      power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current,
                      After_Filter_Omega);

  Output();

  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE) {
    Feedforward_Voltage = 0.0f;
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
  }
}

void Class_Motor_GM6020_Fourier::PID_Calculate() {
  switch (Motor_DJI_Control_Method) {
  case (Motor_DJI_Control_Method_VOLTAGE): {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Voltage = 0.0f;
      Target_Current = 0.0f;
    }
    break;
  }
  case (Motor_DJI_Control_Method_CURRENT): {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      PID_Current.Set_Target(Target_Current + Feedforward_Current);
      PID_Current.Set_Now(Rx_Data.Now_Current);
      PID_Current.PID_Process();

      Target_Voltage = PID_Current.Get_Out();
    }
    break;
  }
  case (Motor_DJI_Control_Method_OMEGA): {
    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(After_Filter_Omega);
    PID_Omega.PID_Process();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = PID_Omega.Get_Out();
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = PID_Omega.Get_Out();
    }
    break;
  }
  case (Motor_DJI_Control_Method_ANGLE): {
    PID_Angle.Set_Target(Target_Angle);
    PID_Angle.Set_Now(Rx_Data.Now_Angle);
    PID_Angle.PID_Process();

    Target_Omega = PID_Angle.Get_Out();

    PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
    PID_Omega.Set_Now(After_Filter_Omega);
    PID_Omega.PID_Process();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = PID_Omega.Get_Out();
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = PID_Omega.Get_Out();
    }
    break;
  }
  default: {
    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
      Target_Voltage = 0.0f;
    } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
      Target_Current = 0.0f;
    }
    break;
  }
  }
}

void Class_Motor_GM6020_Fourier::Power_Limit_Calculate() {
  if (Power_Estimate > 0.0f && Power_Factor < 1.0f) {
    float a = Power_K_2;
    float b = Power_K_0 * After_Filter_Omega;
    float c = Power_A + Power_K_1 * After_Filter_Omega * After_Filter_Omega -
              Power_Factor * Power_Estimate;
    float delta = b * b - 4.0f * a * c;
    float h = 0.0f;

    if (delta < 0.0f) {
      Target_Current = 0.0f;
    } else {
      arm_sqrt_f32(delta, &h);
      float result_1 = (-b + h) / (2.0f * a);
      float result_2 = (-b - h) / (2.0f * a);

      if ((result_1 > 0.0f && result_2 < 0.0f) ||
          (result_1 < 0.0f && result_2 > 0.0f)) {
        if ((Target_Current > 0.0f && result_1 > 0.0f) ||
            (Target_Current < 0.0f && result_1 < 0.0f)) {
          Target_Current = result_1;
        } else {
          Target_Current = result_2;
        }
      } else if (fabsf(result_1) < fabsf(result_2)) {
        Target_Current = result_1;
      } else {
        Target_Current = result_2;
      }
    }
  }
}

void Class_Motor_GM6020_Fourier::RTOS_Power_Limit_After_Calculate_Callback() {
  if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE) {
    Power_Limit_Calculate();
  }

  if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT) {
    float tmp_value = Target_Voltage + Feedforward_Voltage;
    Out = tmp_value * Voltage_To_Out;
    Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
  } else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023) {
    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);
  }

  Output();

  Feedforward_Voltage = 0.0f;
  Feedforward_Current = 0.0f;
  Feedforward_Omega = 0.0f;
}
