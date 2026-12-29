

/**
 *@brief 这是一坨用于调试的头文件，参考政师傅框架
 *
 *
 */
#ifndef C_BOARD_USER_DEBUG_CONFIG_H
#define C_BOARD_USER_DEBUG_CONFIG_H

#include "stm32f4xx.h"

/**电机开关**/
#define Motor_Base_Switch        1
#define Motor_Gimbal_Switch      1
#define Motor_Booster_Switch     1
#define Motor_All_Switch         1



/**双yaw前向角or偏差角**/
#define Big_Yaw_Forward_Offset    0
#define Small_Yaw_Forward_Offset  0

/**云台pitch偏差角**/
#define Pitch_To_Zero_Offset     0


#endif //C_BOARD_USER_DEBUG_CONFIG_H
