

#ifndef C_BOARD_CHASSIS_H
#define C_BOARD_CHASSIS_H

/**
 * @brief 轮组编号
 * [0] [3]
 * [1] [2]
 * 前x左y上z
 */

/* Includes ------------------------------------------------------------------*/

#include "PID.h"
#include "chassis_motor.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "power_manage.h"
#include "imu.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/



/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type {
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_NORMAL,
};

/**
 * @brief 底盘姿�?
 *
 **/
struct Posture
{
  float roll;
  float pitch;
  float yaw;
};


/**
 * @brief Specialized, 舵轮底盘�?
 *
 */
class Class_Chassis {
public:
  // 底盘速度值PID
  Class_PID PID_Velocity_X;

  // 底盘速度方向PID
  Class_PID PID_Velocity_Y;

  // 底盘角速度PID
  Class_PID PID_Omega;
  // 轮向电机
  Class_Motor_C620_Kalman Motor_Wheel[2];

  // 舵向电机
  Class_Motor_GM6020_Kalman Motor_Steer[2];

  //功率管理
  Class_Power_Manager Chassis_Power_Manage;

  void Init();

  inline float Get_Target_Wheel_Omega(int i);

  inline float Get_Target_Wheel_Current(int i);

  inline float Get_Now_Motor_Power();

  inline float Get_Now_Wheel_Motor_Power();

  inline float Get_Wheel_Factor();

  inline float Get_Now_Velocity_X();

  inline float Get_Now_Velocity_Y();

  inline float Get_Now_Omega();

  inline float Get_Odom_Position_X();

  inline float Get_Odom_Position_Y();

  inline float Get_Odom_Yaw();

  inline float Get_Angle_Pitch();

  inline float Get_Angle_Roll();

  inline float Get_Slope_Direction_X();

  inline float Get_Slope_Direction_Y();

  inline float Get_Slope_Direction_Z();

  inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

  inline float Get_Target_Velocity_X();

  inline float Get_Target_Velocity_Y();

  inline float Get_Target_Omega();

  inline void Set_Power_Limit_Max(float __Power_Limit_Max);

	inline void Set_Energy_Buffer(float __energy);

  inline void
  Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

  inline void Set_Target_Velocity_X(float __Target_Velocity_X);

  inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);

  inline void Set_Target_Omega(float __Target_Omega);

  //绑定外部IMU,用于斜坡动力学规划
  inline void Posture_Bind_IMU (float *roll,float *pitch,float *yaw);

  void RTOS_100ms_Alive_Callback();

  void RTOS_2ms_Calculate_Callback();

  void RTOS_1ms_Calculate_Callback();
	
	
  // 功率限制上限
  float Power_Limit_Max = 50.0f;
	float Energy_buffer = 20.0f;

protected:
  // 初始化相关常�?

  // 常量
  // 轮组方位�?
  const float Wheel_Azimuth[2] = {PI/2, -PI/2};
  //底盘半径
  const float Chassis_Radius = 0.2263f;
  // 轮组半径
  const float Wheel_Radius = 0.0508f;
  // 重心高度
  const float Center_Height = 0.15f;
  //整车重量
  const float Robot_Weight = 20.0f;
  // 单轮驱动力上限 (N), C620峰值20A×Kt÷Wheel_Radius≈78N
  const float Wheel_Force_Max = 100.0f;
  // 斜坡前馈死区阈值，低于此坡度不补偿
  const float Slope_Deadband_Sin = 0.1f;

  // 内部变量

  // 轮向电机静摩擦阻力电流�?
  float Static_Resistance_Wheel_Current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  //轮速积分参数
  float Wheel_Speed_KI[2] = {0.0f,0.0f};
  // 轮速积分项
  float Wheel_Speed_Integral[2] = {0.0f,0.0f};
  // 每轮法向力 (N), 用于打滑限制 [0]=左轮 [1]=右轮
  float Wheel_Normal_Force[2] = {0.0f, 0.0f};
	
	float Steer_Delta_Angle[2] = {0.0f,0.0f};

  // 读变�?

  // 功率
  float Now_Motor_Power = 0.0f;
  float Now_Wheel_Motor_Power = 0.0f;
  float Now_Steer_Motor_Power = 0.0f;

  // 当前速度
  float Now_Velocity_X = 0.0f;
  float Now_Velocity_Y = 0.0f;
  float Now_Omega = 0.0f;


  // 斜坡法向量在底盘方向向量
  float Slope_Direction_X = 0.0f;
  float Slope_Direction_Y = 0.0f;
  float Slope_Direction_Z = 1.0f;


  // 读写变量

  // 底盘控制方法
  Posture Chassis_Posture;    //底盘姿态角
  Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;

  float Target_Steer_Angle[2];
  float Target_Wheel_Current[2];
  float Target_Wheel_Omega[2];

  // 目标速度
  float Target_Velocity_X = 0.0f;
  float Target_Velocity_Y = 0.0f;
  float Target_Omega = 0.0f;

  // 斜坡动力学规划 - 重力分量前馈补偿
  float Slope_Feedforward_Force_X = 0.0f;
  float Slope_Feedforward_Force_Y = 0.0f;
  // 内部函数

  void Self_Resolution();

  void Kinematics_Inverse_Resolution();

  void Output_To_Dynamics();

  void Slope_Feedforward_Calculate();

  void Dynamics_Inverse_Resolution();

  void _Friction_Force_Allot(float *tmp_force);

  void Output_To_Motor();

  void _Steer_Motor_Kinematics_Nearest_Transposition();

  float _Wheel_Speed_Suppression_Factor(float steer_error);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/*
 *
 * @brief 获取轮组目标速度
 *
 */
inline float Class_Chassis::Get_Target_Wheel_Omega(int i) {
  if (i < 4 && i >= 0) {
    return (Target_Wheel_Omega[i]);
  } else {
    return (0.0f);
  }
}

inline float Class_Chassis::Get_Target_Wheel_Current(int i) {
  if (i < 4 && i >= 0) {
    return (Target_Wheel_Current[i]);
  } else {
    return (0.0f);
  }
}

/**
 * @brief 获取功率
 *
 * @return float 功率
 */
inline float Class_Chassis::Get_Now_Motor_Power() { return (Now_Motor_Power); }



/**
 * @brief 获取当前速度X
 *
 * @return float 当前速度X
 */
inline float Class_Chassis::Get_Now_Velocity_X() { return (Now_Velocity_X); }

/**
 * @brief 获取当前速度Y
 *
 * @return float 当前速度Y
 */
inline float Class_Chassis::Get_Now_Velocity_Y() { return (Now_Velocity_Y); }


/**
 * @brief 获取当前角速度
 *
 * @return float 当前角速度
 */
inline float Class_Chassis::Get_Now_Omega() { return (Now_Omega); }



/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_X() {
  return (Slope_Direction_X);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Y() {
  return (Slope_Direction_Y);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Z() {
  return (Slope_Direction_Z);
}

/**
 * @brief 获取底盘控制方法
 *
 * @return Enum_Chassis_Control_Type 底盘控制方法
 */
inline Enum_Chassis_Control_Type Class_Chassis::Get_Chassis_Control_Type() {
  return (Chassis_Control_Type);
}

/**
 * @brief 获取目标速度X
 *
 * @return float 目标速度X
 */
inline float Class_Chassis::Get_Target_Velocity_X() {
  return (Target_Velocity_X);
}

/**
 * @brief 获取目标速度Y
 *
 * @return float 目标速度Y
 */
inline float Class_Chassis::Get_Target_Velocity_Y() {
  return (Target_Velocity_Y);
}

/**
 * @brief 获取目标速度方向
 *
 * @return float 目标速度方向
 */
inline float Class_Chassis::Get_Target_Omega() { return (Target_Omega); }

/**
 * @brief 设定功率控制上限
 *
 * @return __Power_Limit_Max 功率控制上限
 */
inline void Class_Chassis::Set_Power_Limit_Max(float __Power_Limit_Max) {
  Power_Limit_Max = __Power_Limit_Max;
}



inline void Class_Chassis::Set_Energy_Buffer(float __energy)
{
	Energy_buffer = __energy;
}

/**
 * @brief 设定底盘控制方法
 *
 * @param __Chassis_Control_Type 底盘控制方法
 */
inline void Class_Chassis::Set_Chassis_Control_Type(
    Enum_Chassis_Control_Type __Chassis_Control_Type) {
  Chassis_Control_Type = __Chassis_Control_Type;
}

/**
 * @brief 设定目标速度X
 *
 * @param __Target_Velocity_X 目标速度X
 */
inline void Class_Chassis::Set_Target_Velocity_X(float __Target_Velocity_X) {
  Target_Velocity_X = __Target_Velocity_X;
}

/**
 * @brief 设定目标速度Y
 *
 * @param __Target_Velocity_Y 目标速度Y
 */
inline void Class_Chassis::Set_Target_Velocity_Y(float __Target_Velocity_Y) {
  Target_Velocity_Y = __Target_Velocity_Y;
}

/**
 * @brief 设定目标角速度
 *
 * @param __Target_Omega 目标角速度
 */
inline void Class_Chassis::Set_Target_Omega(float __Target_Omega) {
  Target_Omega = __Target_Omega;
}

/**
 *
 * @brief 绑定IMU三轴
 * @param roll
 * @param pitch
 * @param yaw
 */
inline void Class_Chassis::Posture_Bind_IMU(float* roll, float* pitch, float* yaw)
{
  this->Chassis_Posture.roll = *roll;
  this->Chassis_Posture.pitch = *pitch;
  this->Chassis_Posture.yaw = *yaw;
}

#endif //C_BOARD_CHASSIS_H

