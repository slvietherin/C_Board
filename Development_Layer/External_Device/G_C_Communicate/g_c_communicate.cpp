

#include "g_c_communicate.h"
#include "drv_can.h"
#include <cstring>


void G_C_Communicate::Init(Class_Referee *referee, Class_Chassis *chassis)
{
    //绑定裁判系统指针
    this->referee_ptr = referee;
    this->chassis_ptr = chassis;
}


void G_C_Communicate::CAN_RxCpltCallback(struct Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    Flag++;
    Data_Process(Rx_Buffer);
}


void G_C_Communicate::Data_Process(struct Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.StdId)
    {
    case 0x110:
    {
        memcpy((void *)&this->ReceivePacket.target_vx, &Rx_Buffer->Data[0], 4);
        memcpy((void *)&this->ReceivePacket.target_vy, &Rx_Buffer->Data[4], 4);
        break;
    }
    case 0x111:
    {
        memcpy((void *)&this->ReceivePacket.target_vw, &Rx_Buffer->Data[0], 4);
			  this->ReceivePacket.is_gyro = Rx_Buffer->Data[4] & 0x01;
        break;
    }
    default:
        break;
    }
}


/**
 * @brief 100ms 定时器回调，用于在线检测
 * 
 */
void G_C_Communicate::RTOS_100ms_Alive_Callback()
{
    if (Flag == Pre_Flag)
    {
        G_C_Status = G_C_Status_DISABLE;
    }
    else
    {
        G_C_Status = G_C_Status_ENABLE;
        Pre_Flag = Flag;
    }
}


/**
 * @brief 用于整理好通信数据并发送的函数
 * 
 */
 void G_C_Communicate::RTOS_1ms_Calculate_Callback()
 {
        //整理好数据
        this->SendPacket.Enable = (this->G_C_Status == G_C_Status_ENABLE) ? 1 : 0;
        this->SendPacket.Robot_Level = this->referee_ptr->Get_Robot_Level();
        this->SendPacket.Booster_17mm_1_Heat = this->referee_ptr->Get_Shooter_17mm_1_Heat();
        this->SendPacket.Self_Booster_Heat_CD = this->referee_ptr->Get_Shooter_Barrel_Cooling_Value();
        this->SendPacket.Self_Booster_Heat_Max = this->referee_ptr->Get_Shooter_Barrel_Heat_Limit();
        this->SendPacket.Booster_17mm_Speed = this->referee_ptr->Get_Shoot_Initial_Speed();
      
        //打包好数据
        uint8_t data_1[8] = {this->SendPacket.Enable, this->SendPacket.Robot_Level, 
                            (uint8_t)(this->SendPacket.Self_Booster_Heat_Max >> 8), (uint8_t)(this->SendPacket.Self_Booster_Heat_Max & 0xFF),
                            (uint8_t)(this->SendPacket.Self_Booster_Heat_CD >> 8), (uint8_t)(this->SendPacket.Self_Booster_Heat_CD & 0xFF),
                            (uint8_t)(this->SendPacket.Booster_17mm_1_Heat >> 8), (uint8_t)(this->SendPacket.Booster_17mm_1_Heat & 0xFF)};
            uint8_t data_2[8] = {(uint8_t)(this->SendPacket.Booster_17mm_Speed >> 8), (uint8_t)(this->SendPacket.Booster_17mm_Speed & 0xFF),
                            (uint8_t)(this->SendPacket.Chassis_Omega >> 24), (uint8_t)((this->SendPacket.Chassis_Omega >> 16) & 0xFF),
                            (uint8_t)((this->SendPacket.Chassis_Omega >> 8) & 0xFF), (uint8_t)(this->SendPacket.Chassis_Omega & 0xFF),
                            0, 0};
        //发送数据
        CAN_Send_Data(&hcan2, 0x100, data_1, 8);
        CAN_Send_Data(&hcan2, 0x101, data_2, 8);
 }
