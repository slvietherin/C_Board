

#ifndef C_BOARD_RBT_CLASS_H
#define C_BOARD_RBT_CLASS_H

#include "chassis.h"
#include "sampling_queue.h"
#include "fsm_class.h"
#include "slope_class.h"
#include "PID.h"
#include "imu.h"
#include "Serial_Debug.h"
#include "class_timer.h"
#include "referee.h"
#include "vtm_rx.h"
#include "g_c_communicate.h"


extern bool robot_1ms_cycle_flag;
extern bool robot_100ms_cycle_flag ;
extern bool robot_1000ms_cycle_flag ;


class CLASS_ROBOT;

/**
 * @brief 机器人类
 * 
 */
class CLASS_ROBOT
{
public:

    //Vofa_Plot Vofa_SerialPlot;
    Class_Serial_Debug Debug;

    Class_Referee Referee_Master;
    Class_Board_IMU BMI088;

    Class_Chassis Chassis;

    Class_VTM_RX VT03;
    //斜坡函数, 用于斜坡规划
    Class_Slope Slope_Speed_X;
    Class_Slope Slope_Speed_Y;
    Class_Slope Slope_Omega;
    //板间通信
    G_C_Communicate G_C_Comm;

    void Init();

    void RTOS_1000ms_Alive_PeriodElapsedCallback();

    void RTOS_100ms_Alive_PeriodElapsedCallback();

    void RTOS_100ms_Calculate_Callback();

    void RTOS_1ms_Conmunicate_Callback();

    void RTOS_1ms_Calculate_Callback();

    void Main_Loop_Things();
		
		void Chassis_Control();
		
		void Status_Control();

protected:

    uint32_t can_send_counter_10hz = 0;
    uint32_t can_send_counter_3hz = 0;
    
    User_Timer BMI088_Timer;

};



#endif //C_BOARD_RBT_CLASS_H
