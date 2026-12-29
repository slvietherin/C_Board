

#include "rbt_class.h"

#include "can.h"
#include "drv_can.h"
#include "spi.h"
#include "usart.h"

bool robot_1ms_cycle_flag = false;
bool robot_100ms_cycle_flag = false;
bool robot_1000ms_cycle_flag = false;

/**
 * @brief 鎺у埗浜や簰绔垵濮嬪寲
 *
 */
void CLASS_ROBOT::Init()
{
    Debug.Init(&huart1);
    Referee_Master.Init(&huart6);
    //VT03.Init(&huart6);
    BMI088.Init(&hspi1);
    BMI088_Timer.Reset();

    Slope_Speed_X.Init(4.0f/500.0f, 6.0f/500.0f);
    Slope_Speed_Y.Init(4.0f/500.0f, 6.0f/500.0f);
    Slope_Omega.Init(4*PI/500.0f, 6*PI/500.0f);
	   
	  //底盘初始化
	Chassis.Init();
    G_C_Comm.Init(&Referee_Master, &Chassis);

}

/**
 * @brief systick瀹氭椂鍣ㄤ腑鏂畾鏈熸娴嬫ā鍧楁槸鍚﹀瓨娲?
 *
 */
void CLASS_ROBOT::RTOS_1000ms_Alive_PeriodElapsedCallback()
{
    Referee_Master.RTOS_100ms_Alive_Callback();
}

/**
 * @brief systick瀹氭椂鍣ㄤ腑鏂畾鏈熸娴嬫ā鍧楁槸鍚﹀瓨娲?
 *
 */
void CLASS_ROBOT::RTOS_100ms_Alive_PeriodElapsedCallback()
{
    G_C_Comm.RTOS_100ms_Alive_Callback();
    Chassis.RTOS_100ms_Alive_Callback();
	  //VT03.RTOS_100ms_Alive_Callback();
}

void CLASS_ROBOT::RTOS_100ms_Calculate_Callback()
{

}

/**
 * @brief 璁＄畻鍑芥暟
 *
 */
void CLASS_ROBOT::RTOS_1ms_Calculate_Callback()
{
    G_C_Comm.RTOS_1ms_Calculate_Callback();
    //底盘计算
    Chassis.RTOS_1ms_Calculate_Callback();
	 // VT03.RTOS_1ms_Calculate_Callback();
	  Chassis_Control();
}

void CLASS_ROBOT::RTOS_1ms_Conmunicate_Callback()
{
	//dji电机can发送
	  static uint8_t cnt_0 = 0;
	  cnt_0++;
	  if(cnt_0>=2)
		{
		cnt_0 = 0;
	  RTOS_1ms_Motor_CAN_Send_Data();
		}
	
    //MEKF融合姿态解算
    BMI088.RTOS_IMU_1ms_Sampling_Task();
    BMI088_Timer.Get_Dt_Result();
    BMI088.Set_EKF_Dt(BMI088_Timer.dt);
    BMI088.RTOS_IMU_1ms_EKF_Callback();

    // 姿态绑定至底盘（斜坡动力学补偿需要车身姿态角）
    float imu_roll = BMI088.Get_Roll();
    float imu_pitch = BMI088.Get_Pitch();
    float imu_yaw = BMI088.Get_Yaw();
    Chassis.Posture_Bind_IMU(&imu_roll, &imu_pitch, &imu_yaw);



    static uint8_t cnt =0;
    cnt++;
    if (cnt>=20)
    {
        cnt = 0;
			float debug;
			if(VT03.Get_Status() == VTM_RX_Status_DISABLE)
			{
				debug = 0;
			}
			else debug = 1;
			float temp[2];
			memcpy(temp ,CAN1_0x300_Rx_Data , 8);
//     Debug.Plot(12,Chassis.Motor_Steer[0].Get_Target_Angle(),Chassis.Motor_Steer[0].Get_Now_Angle(),Chassis.Motor_Steer[0].Get_Target_Omega(),
//     Chassis.Motor_Steer[0].Get_Now_Omega(),Chassis.Motor_Steer[0].Get_Real_Omega(),Chassis.Get_Target_Velocity_X(),Chassis.Get_Now_Velocity_X(),VT03.Get_Channel_0(),debug);
	//		Debug.Plot(6,Chassis.Motor_Steer[1].Get_Now_Current(),Chassis.Motor_Steer[1].Get_Now_Omega(),temp[1]*0.001f,Chassis.Motor_Steer[1].Get_Now_Power(),Chassis.Get_Now_Motor_Power());
    Debug.Plot(5,Chassis.Get_Target_Omega(),Chassis.Get_Now_Omega(),BMI088.Get_Gyro_Z(),G_C_Comm.SendPacket.Chassis_Omega,Chassis.Get_Now_Motor_Power());
		}
}

void CLASS_ROBOT::Chassis_Control()
{
	
	Chassis.Power_Limit_Max = Referee_Master.Get_Chassis_Power_Limit();
	Chassis.Energy_buffer = Referee_Master.Get_Buffer_Energy();
	
	if(G_C_Comm.ReceivePacket.is_gyro)
	{
    Slope_Speed_X.Set_Target(-G_C_Comm.ReceivePacket.target_vx);
    Slope_Speed_Y.Set_Target(G_C_Comm.ReceivePacket.target_vy);
    Slope_Omega.Set_Target(-G_C_Comm.ReceivePacket.target_vw);

    Slope_Speed_X.Set_Now_Real(Chassis.Get_Now_Velocity_X());
    Slope_Speed_Y.Set_Now_Real(Chassis.Get_Now_Velocity_Y());
    Slope_Omega.Set_Now_Real(Chassis.Get_Now_Omega());

    Slope_Speed_X.TIM_Calculate_PeriodElapsedCallback();
    Slope_Speed_Y.TIM_Calculate_PeriodElapsedCallback();
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();

    Chassis.Set_Target_Velocity_X(Slope_Speed_X.Get_Out());
    Chassis.Set_Target_Velocity_Y(Slope_Speed_Y.Get_Out());
    Chassis.Set_Target_Omega(Slope_Omega.Get_Out());
	}
	else{
		Chassis.Set_Target_Velocity_X(-G_C_Comm.ReceivePacket.target_vx);
    Chassis.Set_Target_Velocity_Y(G_C_Comm.ReceivePacket.target_vy);
    Chassis.Set_Target_Omega(-G_C_Comm.ReceivePacket.target_vw);
	}
	
	G_C_Comm.Set_Chassis_Omega(Chassis.Get_Now_Omega());
}

/**
 * @brief 杩欓噷涓昏鍐欎氦浜掑眰閫昏緫锛屽鍛ㄦ湡鎬ф�闇€鑰冭檻
 */
void CLASS_ROBOT::Main_Loop_Things()
{
    if (robot_1ms_cycle_flag)
    {
        robot_1ms_cycle_flag = false;
        RTOS_1ms_Conmunicate_Callback();
        RTOS_1ms_Calculate_Callback();
    }

    if (robot_100ms_cycle_flag)
    {
        robot_100ms_cycle_flag = false;
        RTOS_100ms_Calculate_Callback();
        RTOS_100ms_Alive_PeriodElapsedCallback();
    }

    if (robot_1000ms_cycle_flag)
    {
        robot_1000ms_cycle_flag = false;
        RTOS_1000ms_Alive_PeriodElapsedCallback();
    }
}
