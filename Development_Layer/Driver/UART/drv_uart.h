#ifndef DRV_USART_H
#define DRV_USART_H

#include "usart.h"
#include "stm32f4xx_hal.h"

#define UART_DEVICE_MAX_NUM 6       // 最大串口数量
#define UART_BUFFER_SIZE 512        // 缓冲区深度
#define UART_SLOT_COUNT 2           // 双缓冲

typedef void (*UART_Call_Back)(uint8_t *Buffer, uint16_t Length);

struct Struct_UART_Manage_Object {
    UART_HandleTypeDef *huart;
    uint8_t Rx_Buffer[UART_SLOT_COUNT][UART_BUFFER_SIZE];
    uint8_t Rx_Slot_Index;
    uint16_t Max_Rx_Length;
    UART_Call_Back Callback_Function;
};

// 核心接口
Struct_UART_Manage_Object* UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Max_Rx_Length);
uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length);
void UART_Reinit(UART_HandleTypeDef *huart);

#endif
