

#include "callback_task.h"

#include "rbt_class.h"

/**--- 无敌·哨兵！！！ ---**/

CLASS_ROBOT  robot;


uint32_t flag = 0;

/**
 * @brief CAN1回调函数
 *
 * @param CAN_RxMessage CAN1收到的消息
 */
void Device_CAN1_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage)
{
    switch (CAN_RxMessage->Header.StdId)
    {
    case 0x201:
        robot.Chassis.Motor_Wheel[0].CAN_RxCpltCallback(CAN_RxMessage->Data);
        break;
    case 0x202:
        robot.Chassis.Motor_Wheel[1].CAN_RxCpltCallback(CAN_RxMessage->Data);
        break;

    case 0x205:
        robot.Chassis.Motor_Steer[0].CAN_RxCpltCallback(CAN_RxMessage->Data);
        break;
    case 0x206:
        robot.Chassis.Motor_Steer[1].CAN_RxCpltCallback(CAN_RxMessage->Data);
        break;
    case 0x300:
        memcpy(CAN1_0x300_Rx_Data, CAN_RxMessage->Data, 8);
        break;
        
    }
}

/**
 * @brief CAN2回调函数
 *
 * @param CAN_RxMessage CAN2收到的消息
 */
void Device_CAN2_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage)
{
    switch (CAN_RxMessage->Header.StdId)
    {
    case 0x110:
    {
        robot.G_C_Comm.CAN_RxCpltCallback(CAN_RxMessage);
        break;
    }
    case 0x111:
    {
        robot.G_C_Comm.CAN_RxCpltCallback(CAN_RxMessage);
        break;
    }
    }
}

/**
 * @brief c板串口1回调函数
 * 
 * @param Buffer 
 * @param Length 
 */
void UART1_Rx_Callback(uint8_t *Buffer, uint16_t Length)
{
float temp;
  memcpy(&temp, Buffer + 4, 4);
  if (Buffer[0] == 0xAA && Buffer[1] == 0xFF && Buffer[2] == 0x00) {
    switch (Buffer[3]) {
    case (0x10): {
   robot.Chassis.Motor_Steer[0].PID_Angle.Set_K_P(temp);
		//	robot.Chassis.Motor_Steer[0].PID_Omega.Set_K_P(temp);
      break;
    }
    case (0x11): {
    robot.Chassis.Motor_Steer[0].PID_Angle.Set_K_I(temp);
	//		robot.Chassis.Motor_Steer[0].PID_Omega.Set_K_I(temp);
      break;
    }
    case (0x12): {
    robot.Chassis.Motor_Steer[0].PID_Angle.Set_K_D(temp);
	//		robot.Chassis.Motor_Steer[0].PID_Omega.Set_K_D(temp);
      break;
    }
		case (0x13):{
    robot.Chassis.Motor_Steer[0].PID_Angle.Set_K_F(temp);
			break;
		}
    case (0x14): {
  robot.Chassis.Motor_Steer[1].Set_Target_Angle(temp);
		//	robot.Chassis.Motor_Steer[0].Set_Target_Omega(temp);
      break;
    }
		case (0x15): {

			break;
    }
		case (0x16):
		{
			if(temp != 0.0f)
			{
			
			}
			break;
		}
  }
}
}   

/**
 * @brief C板串口6回调函数
 * 
 * @param Buffer 
 * @param Length 
 */
void UART6_Rx_Callback(uint8_t *Buffer, uint16_t Length)
{

}


/**
 * @brief 定时获取IMU数据回调函数
 * 
 * @param Length 
 */
void Board_IMU_SPI_Callback(uint16_t Length)
{

}



//IMU定时器计时
void TIM_IMU_1ms_MEKF_Callback()
{

}

void TIM2_System_Tick_Callback()
{
  robot_1ms_cycle_flag = true;

  // 1ms_检测
  static uint8_t cnt_100ms = 0;
  static uint16_t cnt_1000ms = 0;

  cnt_100ms++;
  cnt_1000ms++;

  if (cnt_100ms == 100) {
    robot_100ms_cycle_flag = true;
    cnt_100ms = 0;
  }
  if (cnt_1000ms == 1000) {
    robot_1000ms_cycle_flag = true;
    cnt_1000ms = 0;
  }
}




