

#ifndef C_BOARD_G_C_COMMUNICATE_H
#define C_BOARD_G_C_COMMUNICATE_H

#include "stm32f4xx_hal.h"
#include "referee.h"
#include "chassis.h"
#include <cstring>

/**
 * @brief 通信状态枚举
 * 
 */
enum Enum_G_C_Status
{
    G_C_Status_DISABLE = 0,
    G_C_Status_ENABLE,
};


//云台接收通信案例(底盘←云台, 云台发送给底盘的目标速度)
struct G_C_Data
{
	float target_vx;
	float target_vy;
	float target_vw;
	bool is_gyro;
}__attribute__((packed));



//云台发送通信案例(底盘→云台, 底盘发送给云台的裁判系统数据)
struct G_C_SendPacket
{
 uint8_t  Enable : 1;  
 uint8_t  Robot_Level : 3; 
 uint32_t Self_Booster_Heat_Max : 16; //云台热量上限
 uint32_t Self_Booster_Heat_CD : 16;  //云台热量冷却CD
 uint32_t Booster_17mm_1_Heat : 16;   //云台17mm热量
 uint32_t Booster_17mm_Speed : 16;   //云台17mm弹丸速度
  uint32_t Chassis_Omega;         //底盘旋转速度

}__attribute__((packed));

struct Struct_CAN_Rx_Buffer;

class G_C_Communicate
{
public:
    void Init(Class_Referee *referee, Class_Chassis *chassis);
    //这里的状态是裁判系统在线 & 板间通信使能
    inline bool Get_Status();
    inline void Set_Enable(uint8_t __enable);
    inline void Set_Robot_Level(uint8_t level);
    inline void Set_Self_Booster_Heat_Max(uint16_t heat_max);
    inline void Set_Self_Booster_Heat_CD(uint16_t heat_cd);
    inline void Set_Booster_17mm_1_Heat(uint16_t heat);
    inline void Set_Chassis_Omega(float omega);

    void CAN_RxCpltCallback(struct Struct_CAN_Rx_Buffer *Rx_Buffer);
    void RTOS_100ms_Alive_Callback();
    void RTOS_1ms_Calculate_Callback();
    //底盘计算周期是0.002s，云台计算周期是0.001s，通信周期需要合理
     G_C_SendPacket SendPacket;
     G_C_Data ReceivePacket;
  
protected:
    void Data_Process(struct Struct_CAN_Rx_Buffer *Rx_Buffer);
    //绑定裁判系统指针
    Class_Referee *referee_ptr;
    Class_Chassis *chassis_ptr;
     Enum_G_C_Status G_C_Status = G_C_Status_DISABLE;
    uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;
};


/**
 * @brief 这里的状态是裁判系统在线 & 板间通信使能
 * 
 * @return true 
 * @return false 
 */
inline bool G_C_Communicate::Get_Status()
{
    bool communication_enbale = (this->G_C_Status == G_C_Status_ENABLE) ? true : false;
    return (communication_enbale);
}


inline void G_C_Communicate::Set_Enable(uint8_t __enable)
{
    this->SendPacket.Enable = __enable;
}

inline void G_C_Communicate::Set_Robot_Level(uint8_t level)
{
    this->SendPacket.Robot_Level = level;
}

inline void G_C_Communicate::Set_Self_Booster_Heat_Max(uint16_t heat_max)
{
    this->SendPacket.Self_Booster_Heat_Max = heat_max;
}

inline void G_C_Communicate::Set_Self_Booster_Heat_CD(uint16_t heat_cd)
{
    this->SendPacket.Self_Booster_Heat_CD = heat_cd;
}

inline void G_C_Communicate::Set_Booster_17mm_1_Heat(uint16_t heat)
{
    this->SendPacket.Booster_17mm_1_Heat = heat;
}

inline void G_C_Communicate::Set_Chassis_Omega(float omega)
{
    memcpy((void *)&this->SendPacket.Chassis_Omega, &omega, 4);
}






#endif //C_BOARD_G_C_COMMUNICATE_H
