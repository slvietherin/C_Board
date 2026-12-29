

#include "chassis.h"


/**
 * @brief 底盘初始化函数
 * @details 该函数完成底盘速度环、角速度环、轮毂电机以及轮式里程计的初始化配置
 */
void Class_Chassis::Init() {
  PID_Velocity_X.Init(600.0f, 0.0f, 0.0f, 0.0f,0.0f, 0.0f, 5000.0f, 0.002f);
  PID_Velocity_Y.Init(600.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 5000.0f, 0.002f);
  PID_Omega.Init(25.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2000.0f, 0.002f);

  /* 轮式里程计按 1ms 控制周期进行积分更新 */

  Motor_Wheel[0].Init(&hcan1, Motor_DJI_ID_0x201,
                      Motor_DJI_Control_Method_CURRENT, 15.764f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384.0f);
  Motor_Wheel[1].Init(&hcan1, Motor_DJI_ID_0x202,
                      Motor_DJI_Control_Method_CURRENT, 15.764f,
                      Motor_DJI_Power_Limit_Status_ENABLE, 16384.0f);

  Motor_Steer[0].Init(&hcan1, Motor_DJI_ID_0x205,
                      Motor_DJI_Control_Method_ANGLE, -2007, Motor_DJI_GM6020_Driver_Version_2023,
                      Motor_DJI_Power_Limit_Status_ENABLE, 24000.0f,16384.0f);
  Motor_Steer[1].Init(&hcan1, Motor_DJI_ID_0x206,
                      Motor_DJI_Control_Method_ANGLE, -7525, Motor_DJI_GM6020_Driver_Version_2023,
                      Motor_DJI_Power_Limit_Status_ENABLE, 24000.0f,16384.0f);


  Motor_Steer[0].PID_Angle.Init(15.0f, 0.0f, 0.0005f, 0.0f, 0.0f, PI, 4.0f * PI,
                                0.002f);
  Motor_Steer[1].PID_Angle.Init(15.0f, 0.0f, 0.0005f, 0.0f, 0.0f, PI, 4.0f * PI,
                                0.002f);

  Motor_Steer[0].PID_Omega.Init(0.11f, 1.0f, 0.000f, 0.0f, 0.0f, 1.2f, 2.0f,
                                0.002f);
  Motor_Steer[1].PID_Omega.Init(0.11f, 1.0f, 0.000f, 0.0f, 0.0f, 1.2f, 2.0f,
                                0.002f);
}

/**
 * @brief 定期检测底盘电机存活状态
 * @details 该函数轮询四个底盘电机的在线状态，若任意电机离线则关闭底盘控制
 */
void Class_Chassis::RTOS_100ms_Alive_Callback() {
  for (int i = 0; i < 2; i++) {
    Motor_Wheel[i].RTOS_100ms_Alive_Callback();
    Motor_Steer[i].RTOS_100ms_Alive_Callback();
  }

  for (int i = 0; i < 2; i++) {
    if (Motor_Wheel[i].Get_Status() != Motor_DJI_Status_ENABLE) {
      this->Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
      return;
    }
  }
  for (int i = 0; i < 2; i++) {
    if (Motor_Steer[i].Get_Status() != Motor_DM_Status_ENABLE) {
      this->Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
      return;
    }
  }

  this->Set_Chassis_Control_Type(Chassis_Control_Type_NORMAL);
}

/**
 * @brief 底盘 1ms 周期计算回调函数
 * @details 该函数完成底盘状态解算、逆运动学解算、动力学输出以及电机输出
 */
void Class_Chassis::RTOS_1ms_Calculate_Callback() {
  Self_Resolution();
  // 每2ms计算一次
  static uint8_t cnt = 0;
  cnt++;
  if(cnt == 2)
  {
    cnt = 0;
    RTOS_2ms_Calculate_Callback();
  }
}

/*
 * @brief 底盘 2ms 周期计算回调函数
 * @details 该函数完成底盘状态解算、逆运动学解算、动力学输出以及电机输出
*/
void Class_Chassis::RTOS_2ms_Calculate_Callback() {

  Kinematics_Inverse_Resolution();

  Output_To_Dynamics();

  Dynamics_Inverse_Resolution();

  Output_To_Motor();
}


/**
 * @brief 自身解算
 * @details 根据电机编码器与陀螺仪计算当前底盘速度和角速度
 */
void Class_Chassis::Self_Resolution() {
   // 根据电机编码器与陀螺仪计算速度和角度

    Now_Velocity_X = 0.0f;
    Now_Velocity_Y = 0.0f;
    Now_Omega = 0.0f;

    // 轮速计的计算方式

    for (int i = 0; i < 2; i++)
    {
        Now_Velocity_X += (Motor_Wheel[i].Get_Now_Omega() * arm_cos_f32(Motor_Steer[i].Get_Now_Angle()) * Wheel_Radius) / 2.0f;
        Now_Velocity_Y += (Motor_Wheel[i].Get_Now_Omega() * arm_sin_f32(Motor_Steer[i].Get_Now_Angle()) * Wheel_Radius) / 2.0f;
        Now_Omega += (Motor_Wheel[i].Get_Now_Omega() * arm_sin_f32(Motor_Steer[i].Get_Now_Angle() - Wheel_Azimuth[i]) * Wheel_Radius / Chassis_Radius) / 2.0f;
    }

    // 角度解算
    float pitch = Chassis_Posture.pitch * DEG_TO_RAD;
    float roll = Chassis_Posture.roll * DEG_TO_RAD;
    if (isnan(pitch) == true || isnan(roll) == true)
    {
        pitch = 0.0f;
        roll = 0.0f;
    }

    
    // X轴方向为正前，Y轴方向为左，Z轴方向为上
    Slope_Direction_X =  arm_sin_f32(pitch);
    Slope_Direction_Y =  -arm_cos_f32(pitch) * arm_sin_f32(roll);
    Slope_Direction_Z =  arm_cos_f32(pitch) * arm_cos_f32(roll);

    // 计算功率值
    Now_Motor_Power = 0.0f;
    Now_Steer_Motor_Power = 0.0f;
    Now_Wheel_Motor_Power = 0.0f;
    for (int i = 0; i < 2; i++)
    {
        Now_Motor_Power += Motor_Steer[i].Get_Now_Power() + Motor_Wheel[i].Get_Now_Power();
        Now_Steer_Motor_Power += Motor_Steer[i].Get_Now_Power();
        Now_Wheel_Motor_Power += Motor_Wheel[i].Get_Now_Power();
    }

    // 斜坡前馈计算（在斜坡法向量计算完成后立即调用）
    Slope_Feedforward_Calculate();
}

/**
 * @brief 逆运动学解算
 * @details 根据底盘整体速度解算出各轮组的角速度目标值
 */
void Class_Chassis::Kinematics_Inverse_Resolution() {
  for (int i = 0; i < 2; i++) {
    float tmp_velocity_x, tmp_velocity_y, tmp_velocity_modulus;

    tmp_velocity_x =
        Target_Velocity_X - Target_Omega * Chassis_Radius * arm_sin_f32(Wheel_Azimuth[i]);
    tmp_velocity_y =
        Target_Velocity_Y + Target_Omega * Chassis_Radius * arm_cos_f32(Wheel_Azimuth[i]);
    arm_sqrt_f32(tmp_velocity_x * tmp_velocity_x + tmp_velocity_y * tmp_velocity_y,
                 &tmp_velocity_modulus);

    Target_Wheel_Omega[i] = tmp_velocity_modulus / Wheel_Radius;

    if (tmp_velocity_modulus >= 0.05f) {
      Target_Steer_Angle[i] = atan2f(tmp_velocity_y, tmp_velocity_x);
    }
  }
  //舵轮角度就近转位
  _Steer_Motor_Kinematics_Nearest_Transposition();
  //轮向电机速度优化
  for (int i = 0; i < 2; i++) {
    Target_Wheel_Omega[i] = _Wheel_Speed_Suppression_Factor(Steer_Delta_Angle[i]) * Target_Wheel_Omega[i];
  }
}

/**
 * @brief 动力学输出
 * @details 将速度环输出分配至各轮组电流目标
 */
void Class_Chassis::Output_To_Dynamics() {
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 底盘失能
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
        break;
    }
    case (Chassis_Control_Type_NORMAL):
    {

        PID_Velocity_X.Set_Target(Target_Velocity_X);
        PID_Velocity_X.Set_Now(Now_Velocity_X);
        PID_Velocity_X.PID_Process();

        PID_Velocity_Y.Set_Target(Target_Velocity_Y);
        PID_Velocity_Y.Set_Now(Now_Velocity_Y);
        PID_Velocity_Y.PID_Process();

        PID_Omega.Set_Target(Target_Omega);
        PID_Omega.Set_Now(Now_Omega);
        PID_Omega.PID_Process();

        break;
    }
}
}

void Class_Chassis::Slope_Feedforward_Calculate()
{
    float g_force = Robot_Weight * 9.81f;

    // 死区：坡度角小于约2°时静摩擦力足够，无需前馈补偿，避免IMU噪声误触发
    float tilt_sin_sq = Slope_Direction_X * Slope_Direction_X + Slope_Direction_Y * Slope_Direction_Y;
    if (tilt_sin_sq < Slope_Deadband_Sin * Slope_Deadband_Sin)
    {
        Slope_Feedforward_Force_X = 0.0f;
        Slope_Feedforward_Force_Y = 0.0f;
    }
    else
    {
        // 重力下滑力分量（车体系，前X左Y上Z）
        // Slope_Direction 指向"山上"（与重力下滑方向相反），前馈力同向
        Slope_Feedforward_Force_X = g_force * Slope_Direction_X;
        Slope_Feedforward_Force_Y = -g_force * Slope_Direction_Y;
    }

    // 每轮法向力计算（用于打滑限制）
    float N_base_per_wheel = g_force * Slope_Direction_Z * 0.5f;
    // 负载转移量: ΔN = mg*h*(-Slope_Direction_Y)/(2*CR)
    float deltaN = g_force * Center_Height * (-Slope_Direction_Y) / (2.0f * Chassis_Radius);

    Wheel_Normal_Force[0] = N_base_per_wheel - deltaN;   // 左轮 (+Y)
    Wheel_Normal_Force[1] = N_base_per_wheel + deltaN;   // 右轮 (-Y)

    if (Wheel_Normal_Force[0] < 0.0f) Wheel_Normal_Force[0] = 0.0f;
    if (Wheel_Normal_Force[1] < 0.0f) Wheel_Normal_Force[1] = 0.0f;
}


/**
 * @brief 动力学逆解算
 * @details 根据各轮组电流目标值解算出各轮组的角速度目标值
 */
void Class_Chassis::Dynamics_Inverse_Resolution() {

    float force_x, force_y, torque_omega;

    force_x = PID_Velocity_X.Get_Out() + Slope_Feedforward_Force_X;
    force_y = PID_Velocity_Y.Get_Out() + Slope_Feedforward_Force_Y;
    torque_omega = PID_Omega.Get_Out();

    // 每个轮的扭力
    float tmp_force[2];
    for (int i = 0; i < 2; i++)
    {
        // 解算到每个轮组的具体摩擦力
        tmp_force[i] = (force_x * arm_cos_f32(Motor_Steer[i].Get_Now_Angle()) + force_y * arm_sin_f32(Motor_Steer[i].Get_Now_Angle()) - 
        torque_omega / Chassis_Radius * arm_sin_f32(Wheel_Azimuth[i] - Motor_Steer[i].Get_Now_Angle())) / 2.0f;
    }

    // 法向力摩擦限制 + 力重分配,暂时不给
    //_Friction_Force_Allot(tmp_force);

    for (int i = 0; i < 2; i++)
    {
         Wheel_Speed_Integral[i] += (Target_Wheel_Omega[i] - Motor_Wheel[i].Get_Now_Omega()) * 0.002f;
        // 摩擦力转换至扭矩
        Target_Wheel_Current[i] = tmp_force[i] * Wheel_Radius + (Target_Wheel_Omega[i]-Motor_Wheel[i].Get_Now_Omega());
    }
}

/**
 * @brief 按法向力比例重分配各轮驱动力
 * @details 重载轮承担更多力、轻载轮承担更少，总和不变。PID会补偿由此产生的偏航扰动
 * @param tmp_force 各轮驱动力数组 (in/out)
 */
void Class_Chassis::_Friction_Force_Allot(float *tmp_force) {
    float N_total = Wheel_Normal_Force[0] + Wheel_Normal_Force[1];
    if (N_total < 0.01f) return;

    float inv_N = 1.0f / N_total;
    float ratio[2];
    ratio[0] = Wheel_Normal_Force[0] * inv_N;
    ratio[1] = Wheel_Normal_Force[1] * inv_N;

    // 分离共模（平移力）和差模（偏航力矩）
    float F_cm = (tmp_force[0] + tmp_force[1]) * 0.5f;
    float F_dm = (tmp_force[0] - tmp_force[1]) * 0.5f;

    // 仅共模分量按法向力比例重分配，差模分量保持不变
    tmp_force[0] = 2.0f * ratio[0] * F_cm + F_dm;
    tmp_force[1] = 2.0f * ratio[1] * F_cm - F_dm;

    // 上限保护
    for (uint8_t i = 0; i < 2; i++) {
        Math_Constrain(&tmp_force[i], -Wheel_Force_Max, Wheel_Force_Max);
    }
}

/**
 * @brief 输出至电机
 * @details 将各轮组电流目标值发送至电机驱动
 */
void Class_Chassis::Output_To_Motor() {
  if (Chassis_Control_Type == Chassis_Control_Type_DISABLE) {
    for (int i = 0; i < 2; i++) {
      Motor_Wheel[i].Set_Target_Current(0.0f);
    }
    for (int i = 0; i < 2; i++) {
      Motor_Steer[i].PID_Omega.Set_Target(0.0f);
      Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
    }
  }
  else if (Chassis_Control_Type == Chassis_Control_Type_NORMAL)
  {
    for (int i = 0; i < 2; i++) {
    Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
    Motor_Wheel[i].Set_Target_Current(Target_Wheel_Current[i]);
    Motor_Wheel[i].RTOS_Calculate_Callback();

    Motor_Steer[i].Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
    Motor_Steer[i].Set_Target_Angle(Target_Steer_Angle[i]);
    Motor_Steer[i].RTOS_Calculate_Callback();
  }
  }
  Chassis_Power_Manage.Control(Power_Limit_Max, Energy_buffer, &Motor_Steer[0],&Motor_Steer[1], &Motor_Wheel[0],&Motor_Wheel[1]);
  // 电机功率限制
  for (int i = 0; i < 2; i++) {
    Motor_Wheel[i].RTOS_Power_Limit_After_Calculate_Callback();
    Motor_Steer[i].RTOS_Power_Limit_After_Calculate_Callback();
  }
}

/**
 * @brief 舵向电机依照轮向电机目标角速度就近转位
 * @details 对舵轮角度进行归一化处理，确保电机以最短路径到达目标角度
 */
void Class_Chassis::_Steer_Motor_Kinematics_Nearest_Transposition() {
  for (int i = 0; i < 2; i++) {
    float tmp_delta_angle =
        Target_Steer_Angle[i] - Motor_Steer[i].Get_Now_Angle();
    Steer_Delta_Angle[i] = Math_Modulus_Normalization(tmp_delta_angle, 2*PI);

    if (-PI / 2.0f <= Steer_Delta_Angle[i] && Steer_Delta_Angle[i] <= PI / 2.0f) {
      Target_Steer_Angle[i] = Steer_Delta_Angle[i] + Motor_Steer[i].Get_Now_Angle();
    } 
    else {
			Steer_Delta_Angle[i] = Math_Modulus_Normalization(tmp_delta_angle + PI, 2.0f * PI);
      Target_Steer_Angle[i] =
          Steer_Delta_Angle[i] + Motor_Steer[i].Get_Now_Angle();
      Target_Wheel_Omega[i] *= -1.0f;
    }
  }
}

/**
 * @brief 轮组速度抑制因子计算（余弦优化省功率版）
 * @param steer_error 舵轮角度误差,输入需要规划到[-PI/2, PI/2]
 * @return float 速度抑制因子，取值范围 [0.0, 1.0]
 */
float Class_Chassis::_Wheel_Speed_Suppression_Factor(float steer_error) {
  // 角度归一化
  steer_error = Math_Modulus_Normalization(steer_error, PI);
  float abs_error = Math_Abs(steer_error);
  const float range_A = 0.2f;
  const float range_B = 0.5f;
  
  if(abs_error <= range_A)
  {
    return 1.0f;
  }
  else if(abs_error >= range_B)
  {
    return 0.0f;
  }
  else
  {
    //将角度映射到【0,PI/2】
    float tmp_erroe = PI/2.0f * (abs_error - range_A) / (range_B - range_A);
    const float cos_factor = cosf(tmp_erroe);
    return cos_factor * cos_factor;
  }
}
