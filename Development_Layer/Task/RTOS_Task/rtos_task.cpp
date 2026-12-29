

#include "rtos_task.h"

/*添加cpp头文件*/
#include "callback_task.h"
#include "can.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "drv_uart.h"
#include "drv_spi.h"
#include "led_and_buzzer.h"
#include "spi.h"
#include "usart.h"

void Robot_Init_Task()
{
    // 驱动层初始化

    // 点俩灯,
    BSP_Init(Bsp_Green_LED_ON,0.0f); //c板蜂鸣器在0.1-0.9能响，
    // CAN总线初始化
    CAN_Init(&hcan1, Device_CAN1_Callback);
    CAN_Init(&hcan2, Device_CAN2_Callback);
    // UART初始化
	  UART_Init(&huart1,UART1_Rx_Callback,20);

    SPI_Init(&hspi1, Board_IMU_SPI_Callback);

    TIM_Init(&htim2,TIM2_System_Tick_Callback);
    TIM_Init(&htim10, TIM_IMU_1ms_MEKF_Callback);
    // 设备层初始化

    // 串口绘图初始化

    // 战车层初始化

    // 交互层初始化

    //机器人战车初始化
    robot.Init();

    // 使能时钟
    HAL_TIM_Base_Start_IT(&htim2);
    HAL_TIM_Base_Start_IT(&htim3);
    HAL_TIM_Base_Start(&htim4);
    HAL_TIM_Base_Start(&htim10);

    // 标记初始化完成
    init_finished = true;
		
    // 等待系统
    HAL_Delay(1000);

}


void Robot_Loop_Task()
{
    robot.Main_Loop_Things();
}





