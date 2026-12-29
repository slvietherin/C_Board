

#include "drv_can.h"


// 滤波器编号
#define CAN_FILTER(x) ((x) << 3)

// 接收队列
#define CAN_FIFO_0 (0 << 2)
#define CAN_FIFO_1 (1 << 2)

// 标准帧或扩展帧
#define CAN_STDID (0 << 1)
#define CAN_EXTID (1 << 1)

// 数据帧或遥控帧
#define CAN_DATA_TYPE (0 << 0)
#define CAN_REMOTE_TYPE (1 << 0)

/* Private types -------------------------------------------------------------*/
bool init_finished = false;



/* Private variables ---------------------------------------------------------*/


Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};

// CAN 通信发送缓冲区

// 电机共享区
/*-----------------私有变量定义-----------------*/
// CAN1 发送缓存
uint8_t CAN1_0x1fe_Tx_Data[8] = {0};
uint8_t CAN1_0x1ff_Tx_Data[8] = {0};
uint8_t CAN1_0x200_Tx_Data[8] = {0};
uint8_t CAN1_0x2fe_Tx_Data[8] = {0};
uint8_t CAN1_0x2ff_Tx_Data[8] = {0};
uint8_t CAN1_0x3fe_Tx_Data[8] = {0};
uint8_t CAN1_0x4fe_Tx_Data[8] = {0};

// CAN2 发送缓存
uint8_t CAN2_0x1fe_Tx_Data[8] = {0};
uint8_t CAN2_0x1ff_Tx_Data[8] = {0};
uint8_t CAN2_0x200_Tx_Data[8] = {0};
uint8_t CAN2_0x2fe_Tx_Data[8] = {0};
uint8_t CAN2_0x2ff_Tx_Data[8] = {0};
uint8_t CAN2_0x3fe_Tx_Data[8] = {0};
uint8_t CAN2_0x4fe_Tx_Data[8] = {0};

//外部can模块接受缓存
uint8_t CAN1_0x300_Rx_Data[8] = {0};



/* Private function declarations ---------------------------------------------*/







/* function prototypes -------------------------------------------------------*/

/**
 * @brief 配置CAN的过滤器
 *
 * @param hcan CAN编号
 * @param Object_Para 编号 | FIFOx | ID类型 | 帧类型
 * @param ID ID
 * @param Mask_ID 屏蔽位(0x3ff, 0x1fffffff)
 */
void can_filter_mask_config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID)
{
    CAN_FilterTypeDef can_filter_init_structure;

    if (!(Object_Para & 0x02))
    {
        // 标准帧
        // 掩码后ID的高16bit
        can_filter_init_structure.FilterIdHigh = ID << 3 >> 16;
        // 掩码后ID的低16bit
        can_filter_init_structure.FilterIdLow = ID << 3 | ((Object_Para & 0x03) << 1);
        // ID掩码值高16bit
        can_filter_init_structure.FilterMaskIdHigh = Mask_ID << 3 << 16;
        // ID掩码值低16bit
        can_filter_init_structure.FilterMaskIdLow = Mask_ID << 3 | ((Object_Para & 0x03) << 1);
    }
    else
    {
        // 扩展帧
        // 掩码后ID的高16bit
        can_filter_init_structure.FilterIdHigh = ID << 5;
        // 掩码后ID的低16bit
        can_filter_init_structure.FilterIdLow = ((Object_Para & 0x03) << 1);
        // ID掩码值高16bit
        can_filter_init_structure.FilterMaskIdHigh = Mask_ID << 5;
        // ID掩码值低16bit
        can_filter_init_structure.FilterMaskIdLow = ((Object_Para & 0x03) << 1);
    }
    // 滤波器序号, 0-27, 共28个滤波器, 前14个在CAN1, 后14个在CAN2
    can_filter_init_structure.FilterBank = Object_Para >> 3;
    // 滤波器绑定FIFO0
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;
    // 使能滤波器
    can_filter_init_structure.FilterActivation = ENABLE;
    // 滤波器模式，设置ID掩码模式
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    // 32位滤波
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    // 从机模式选择开始单元
    can_filter_init_structure.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}



/**
 * @brief 配置CAN过滤器为范围模式，匹配ID范围内的所有ID
 *
 * @param hcan CAN编号
 * @param Object_Para 编号 | FIFOx | ID类型 | 帧类型
 * @param ID 基础ID (被比较的ID)
 * @param Mask 掩码 (需要比较的位，为1的位必须匹配，为0的位忽略)
 * 
 * @note 例如：ID=0x500, Mask=0xF00 则匹配 0x500-0x5FF 的所有ID
 */
void can_filter_range_config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask)
{
    CAN_FilterTypeDef can_filter_init_structure;

    if (!(Object_Para & 0x02))
    {
        // 标准帧
        can_filter_init_structure.FilterIdHigh = (ID << 3) >> 16;
        can_filter_init_structure.FilterIdLow = (ID << 3) | ((Object_Para & 0x03) << 1);
        can_filter_init_structure.FilterMaskIdHigh = (Mask << 3) >> 16;
        can_filter_init_structure.FilterMaskIdLow = (Mask << 3) | ((Object_Para & 0x03) << 1);
    }
    else
    {
        // 扩展帧
        can_filter_init_structure.FilterIdHigh = ID >> 13;
        can_filter_init_structure.FilterIdLow = (ID << 3) | ((Object_Para & 0x03) << 1);
        can_filter_init_structure.FilterMaskIdHigh = Mask >> 13;
        can_filter_init_structure.FilterMaskIdLow = (Mask << 3) | ((Object_Para & 0x03) << 1);
    }
    
    can_filter_init_structure.FilterBank = Object_Para >> 3;
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;
    can_filter_init_structure.FilterActivation = ENABLE;
    // 掩码模式：范围匹配
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_init_structure.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief 初始化 CAN 总线
 *
 * @param hcan CAN 编号
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    HAL_CAN_Start(hcan);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);


    if (hcan->Instance == CAN1)
    {
        CAN1_Manage_Object.CAN_Handler = hcan;
        CAN1_Manage_Object.Callback_Function = Callback_Function;

        can_filter_mask_config(hcan, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        can_filter_mask_config(hcan, CAN_FILTER(1) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
    else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;

        can_filter_mask_config(hcan, CAN_FILTER(14) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
        can_filter_mask_config(hcan, CAN_FILTER(15) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
}


void RTOS_1ms_Motor_CAN_Send_Data()
{
    CAN_Send_Data(&hcan1 , 0x1fe , CAN1_0x1fe_Tx_Data , 8);
	
	  CAN_Send_Data (&hcan1 ,0x200 ,CAN1_0x200_Tx_Data , 8);
}


// 上位机通信专用 CAN ID 范围
#define H7_UPPER_CAN_ID_BASE        0x400  // 基础 ID
#define H7_UPPER_CAN_ID_MASK        0xF00  // 掩码：高 4 位需要匹配，低 8 位忽略
// 上述配置匹配 0x400 - 0x4FF 范围内的所有 CAN ID

/**
 * @brief 检查 CAN ID 是否为上位机通信 ID 范围内的 ID
 * @param std_id 标准 CAN ID
 * @return true 是上位机通信 ID 范围内，false 不是
 */
bool H7_Upper_Is_Upper_Computer_ID(uint32_t std_id) {
    // 使用掩码检查 ID 是否在范围内
    return ((std_id & H7_UPPER_CAN_ID_MASK) == (H7_UPPER_CAN_ID_BASE & H7_UPPER_CAN_ID_MASK));
}

/**
 * @brief 初始化上位机通信专用 CAN 总线
 * 只接收上位机 ID 范围内的 CAN 消息，不过滤其他 CAN 消息
 * 使用 FIFO0 接收上位机数据，使用 FIFO1 发送响应
 *
 * @param hcan CAN 句柄
 * @param Callback_Function 常规 CAN 回调函数 (可选，为 nullptr 则不注册)
 */
void H7_CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    HAL_CAN_Start(hcan);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);

    if (hcan->Instance == CAN1)
    {
        CAN1_Manage_Object.CAN_Handler = hcan;
        CAN1_Manage_Object.Callback_Function = Callback_Function;

        // FIFO0: 使用范围模式（掩码模式），只接收 0x400-0x4FF 范围内的 ID
        // ID = 0x400, Mask = 0xF00 表示高 4 位必须匹配 (0x4)，低 8 位任意
        can_filter_range_config(hcan, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 
                                H7_UPPER_CAN_ID_BASE, H7_UPPER_CAN_ID_MASK);

        // FIFO1: 保持接收所有消息 (供其他模块使用)
        can_filter_mask_config(hcan, CAN_FILTER(1) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
    else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;

        // CAN2 使用后 14 个滤波器
        can_filter_range_config(hcan, CAN_FILTER(14) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 
                              H7_UPPER_CAN_ID_BASE, H7_UPPER_CAN_ID_MASK);
        can_filter_mask_config(hcan, CAN_FILTER(15) | CAN_FIFO_1 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
}

/**
 * @brief 发送数据帧
 *
 * @param hcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;


    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = Length;

    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}

uint8_t CAN_Send_Data_HighFreq(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;
    
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
    {
        return HAL_ERROR;
    }

    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = Length;

    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}



/**
 * @brief HAL库CAN接收FIFO0中断
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // [关键修复] 必须先读取数据！
    // 即使初始化没完成，也要把数据读出来扔掉，否则中断标志位清不掉，会卡死程序。
    
    if (hcan->Instance == CAN1)
    {
        // 读取数据到缓冲区（这步操作会自动清除硬件中断标志位）
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &CAN1_Manage_Object.Rx_Buffer.Header, CAN1_Manage_Object.Rx_Buffer.Data);
        
        // 读完后，再判断是否处理
        if (init_finished == false) return;

        // 正常回调
        if(CAN1_Manage_Object.Callback_Function != nullptr)
        {
            CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &CAN2_Manage_Object.Rx_Buffer.Header, CAN2_Manage_Object.Rx_Buffer.Data);
        
        if (init_finished == false) return;

        if(CAN2_Manage_Object.Callback_Function != nullptr)
        {
            CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
        }
    }
}

/**
 * @brief HAL库CAN接收FIFO1中断
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 同理修复 FIFO1
    
    if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &CAN1_Manage_Object.Rx_Buffer.Header, CAN1_Manage_Object.Rx_Buffer.Data);
        
        if (init_finished == false) return;

        if(CAN1_Manage_Object.Callback_Function != nullptr)
        {
            CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &CAN2_Manage_Object.Rx_Buffer.Header, CAN2_Manage_Object.Rx_Buffer.Data);
        
        if (init_finished == false) return;

        if(CAN2_Manage_Object.Callback_Function != nullptr)
        {
            CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
        }
    }
}
