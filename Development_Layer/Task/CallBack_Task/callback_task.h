

#ifndef C_BOARD_CALLBACK_TASK_H
#define C_BOARD_CALLBACK_TASK_H


#include "rbt_class.h"
#include "drv_can.h"

extern CLASS_ROBOT robot;



void Device_CAN1_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage);

void Device_CAN2_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage);

void Board_IMU_SPI_Callback(uint16_t Length);

void UART1_Rx_Callback(uint8_t *Buffer, uint16_t Length);
void UART6_Rx_Callback(uint8_t *Buffer, uint16_t Length);

void TIM_IMU_1ms_MEKF_Callback();

void TIM2_System_Tick_Callback();





#endif //C_BOARD_CALLBACK_TASK_H
