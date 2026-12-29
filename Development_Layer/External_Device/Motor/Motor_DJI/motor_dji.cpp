//
// Created by 璋仼娉?on 2025/10/24.
//

#include "motor_dji.h"



/**
 * @brief 鍒嗛厤CAN鍙戦€佺紦鍐插尯
 *
 * @param hcan CAN缂栧彿
 * @param __CAN_ID CAN ID
 * @param __DJI_Motor_Driver_Version 澶х枂椹卞姩鐗堟湰, 褰撲笖浠呭綋褰撳墠琚垎閰嶇數鏈轰负6020, 涓旀槸鐢垫祦椹卞姩鏂扮増鏈椂閫?023, 鍚﹀垯閮芥槸default
 * @return uint8_t* 缂撳啿鍖烘寚閽?
 */
uint8_t *allocate_tx_data(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_ID, Enum_Motor_DJI_GM6020_Driver_Version __DJI_Motor_Driver_Version = Motor_DJI_GM6020_Driver_Version_DEFAULT)
{
    uint8_t *tmp_tx_data_ptr;
    if (hcan->Instance == CAN1)
    {
         switch (__CAN_ID)
        {
        case (Motor_DJI_ID_0x201):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[0]);

            break;
        }
        case (Motor_DJI_ID_0x202):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[2]);

            break;
        }
        case (Motor_DJI_ID_0x203):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[4]);

            break;
        }
        case (Motor_DJI_ID_0x204):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[6]);

            break;
        }
        case (Motor_DJI_ID_0x205):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x206):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x207):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[4]);
            }

            break;
        }
        case (Motor_DJI_ID_0x208):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[6]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[6]);
            }

            break;
        }
        case (Motor_DJI_ID_0x209):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20A):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20B):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[4]);
            }

            break;
        }
        }
    }
    else if (hcan->Instance == CAN2)
    {
         switch (__CAN_ID)
        {
        case (Motor_DJI_ID_0x201):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[0]);

            break;
        }
        case (Motor_DJI_ID_0x202):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[2]);

            break;
        }
        case (Motor_DJI_ID_0x203):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[4]);

            break;
        }
        case (Motor_DJI_ID_0x204):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[6]);

            break;
        }
        case (Motor_DJI_ID_0x205):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x206):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x207):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[4]);
            }

            break;
        }
        case (Motor_DJI_ID_0x208):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[6]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[6]);
            }

            break;
        }
        case (Motor_DJI_ID_0x209):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20A):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20B):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[4]);
            }

            break;
        }
        }
    }

    return (tmp_tx_data_ptr);
}

/**
 * @brief 浼拌鍔熺巼鍊?
 *
 * @param K_0 鐢垫満寤烘ā绯绘暟
 * @param K_1 鐢垫満寤烘ā绯绘暟
 * @param K_2 鐢垫満寤烘ā绯绘暟
 * @param A 鐢垫満寤烘ā绯绘暟
 * @param Current 鐢垫祦
 * @param Omega 瑙掗€熷害
 * @return
 */
float power_calculate(float K_0, float K_1, float K_2, float A, float Current, float Omega)
{
    return (K_0 * Current * Omega + K_1 * Omega * Omega + K_2 * Current * Current + A);
}

/**
 * @brief 鐢垫満鍒濆鍖?
 *
 * @param hcan 缁戝畾鐨凜AN鎬荤嚎
 * @param __CAN_Rx_ID 缁戝畾鐨凜AN ID
 * @param __Motor_DJI_Control_Method 鐢垫満鎺у埗鏂瑰紡, 榛樿瑙掑害
 * @param __Encoder_Offset 缂栫爜鍣ㄥ亸绉? 榛樿0
 * @param __Driver_Version 6020鐢垫満椹卞姩鏂瑰紡, 榛樿鏃х増鐢靛帇鎺у埗
 * @param __Power_Limit_Status 鏄惁寮€鍚姛鐜囨帶鍒?
 * @param __Voltage_Max 鏈€澶ч€熷害, 闇€鏍规嵁涓嶅悓璐熻浇娴嬮噺鍚庤祴鍊? 涔熷氨寮€鐜緭鍑虹敤寰楀埌, 涓嶈繃鎴戞劅瑙夊簲璇ユ病鏈夊钁╁枩娆㈠紑鐜緭鍑鸿繖鐜╂剰
 * @param __Current_Max 鏈€澶х數娴?
 */
void Class_Motor_DJI_GM6020::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, int32_t __Encoder_Offset, Enum_Motor_DJI_GM6020_Driver_Version __Driver_Version, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Voltage_Max, float __Current_Max)
{
    if (hcan->Instance == CAN1)
    {
        CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_Manage_Object = &CAN2_Manage_Object;
    }
    CAN_Rx_ID = __CAN_Rx_ID;
    Motor_DJI_Control_Method = __Motor_DJI_Control_Method;
    Encoder_Offset = __Encoder_Offset;
    Driver_Version = __Driver_Version;
    Power_Limit_Status = __Power_Limit_Status;
    Voltage_Max = __Voltage_Max;
    Current_Max = __Current_Max;
    Tx_Data = allocate_tx_data(hcan, __CAN_Rx_ID, __Driver_Version);
}

/**
 * @brief CAN閫氫俊鎺ユ敹鍥炶皟鍑芥暟
 *
 * @param Rx_Data 鎺ユ敹鐨勬暟鎹?
 */
void Class_Motor_DJI_GM6020::CAN_RxCpltCallback(uint8_t *Rx_Data)
{
    // 婊戝姩绐楀彛, 鍒ゆ柇鐢垫満鏄惁鍦ㄧ嚎
    Flag += 1;

    Data_Process();
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂畾鏈熸娴嬬數鏈烘槸鍚﹀瓨娲?
 *
 */
void Class_Motor_DJI_GM6020::RTOS_100ms_Alive_Callback()
{
    // 鍒ゆ柇璇ユ椂闂存鍐呮槸鍚︽帴鏀惰繃鐢垫満鏁版嵁
    if (Flag == Pre_Flag)
    {
        // 鐢垫満鏂紑杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
    }
    else
    {
        // 鐢垫満淇濇寔杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂绠楀洖璋冨嚱鏁? 璁＄畻鍛ㄦ湡鍙栧喅浜庣數鏈哄弽棣堝懆鏈?
 *
 */
void Class_Motor_DJI_GM6020::RTOS_Calculate_Callback()
{
    PID_Calculate();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Out = tmp_value * Voltage_To_Out;
        Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        Out = tmp_value * Current_To_Out;
        Math_Constrain(&Out, -Current_Max, Current_Max);
    }

    // 璁＄畻鍔熺巼浼拌鍊?
    Power_Estimate = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current, Rx_Data.Now_Omega);

    Output();

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Voltage = 0.0f;
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂姛鐜囨帶鍒跺杽鍚庤绠楀洖璋冨嚱鏁? 璁＄畻鍛ㄦ湡鍙栧喅浜庣數鏈哄弽棣堝懆鏈?
 *
 */
void Class_Motor_DJI_GM6020::RTOS_Power_Limit_After_Calculate_Callback()
{
    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Control();
    }

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Out = tmp_value * Voltage_To_Out;
        Math_Constrain(&Out, -Voltage_Max, Voltage_Max);
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        Out = tmp_value * Current_To_Out;
        Math_Constrain(&Out, -Current_Max, Current_Max);
    }

    Output();

    Feedforward_Voltage = 0.0f;
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

/**
 * @brief 鏁版嵁澶勭悊杩囩▼
 *
 */
void Class_Motor_DJI_GM6020::Data_Process()
{
    // 鏁版嵁澶勭悊杩囩▼
    int16_t delta_encoder;
    uint16_t tmp_encoder;
    int16_t tmp_omega, tmp_current;
    Struct_Motor_DJI_CAN_Rx_Data *tmp_buffer = (Struct_Motor_DJI_CAN_Rx_Data *) CAN_Manage_Object->Rx_Buffer.Data;

    // 澶勭悊澶у皬绔?
    Math_Endian_Reverse_16((void *) &tmp_buffer->Encoder_Reverse, (void *) &tmp_encoder);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Omega_Reverse, (void *) &tmp_omega);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Current_Reverse, (void *) &tmp_current);
    //上电跨圈保护
    if(Rx_Data.First_Frame)
    {
        Rx_Data.Pre_Encoder = tmp_encoder;
        Rx_Data.Total_Round = 0;
        Rx_Data.First_Frame = false;
    }

    // 璁＄畻鍦堟暟涓庢€荤紪鐮佸櫒鍊?
    delta_encoder = tmp_encoder - Rx_Data.Pre_Encoder;
    if (delta_encoder < -Encoder_Num_Per_Round / 2)
    {
        // 姝ｆ柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round++;
    }
    else if (delta_encoder > Encoder_Num_Per_Round / 2)
    {
        // 鍙嶆柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round--;
    }
    Rx_Data.Total_Encoder = Rx_Data.Total_Round * Encoder_Num_Per_Round + tmp_encoder + Encoder_Offset;

    // 璁＄畻鐢垫満鏈韩淇℃伅
    Rx_Data.Now_Angle = (float) Rx_Data.Total_Encoder / (float) Encoder_Num_Per_Round * 2.0f * PI;
    Rx_Data.Now_Omega = (float) tmp_omega * RPM_TO_RADPS;
    Rx_Data.Now_Current = tmp_current / Current_To_Out;
    Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;
    Rx_Data.Now_Power = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Rx_Data.Now_Current, Rx_Data.Now_Omega);

    // 瀛樺偍棰勫淇℃伅
    Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 璁＄畻PID
 *
 */
void Class_Motor_DJI_GM6020::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_VOLTAGE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {

        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Voltage = 0.0f;
            Target_Current = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_CURRENT):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.PID_Process();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {

        }

        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Rx_Data.Now_Omega);
            PID_Omega.PID_Process();

            Target_Voltage = PID_Omega.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Rx_Data.Now_Omega);
            PID_Omega.PID_Process();

            Target_Current = PID_Omega.Get_Out();
        }

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.PID_Process();

            Target_Omega = PID_Angle.Get_Out();

            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Rx_Data.Now_Omega);
            PID_Omega.PID_Process();

            Target_Voltage = PID_Omega.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.PID_Process();

            Target_Omega = PID_Angle.Get_Out();

            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Rx_Data.Now_Omega);
            PID_Omega.PID_Process();

            Target_Current = PID_Omega.Get_Out();
        }

        break;
    }
    default:
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            Target_Voltage = 0.0f;
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Current = 0.0f;
        }

        break;
    }
    }
}

/**
 * @brief 鍔熺巼鎺у埗绠楁硶, 淇敼鐢垫祦鐩爣鍊?
 *
 */
void Class_Motor_DJI_GM6020::Power_Limit_Control()
{
    // 鑻ュ姛鐜囦负姝ｅ垯鑰冭檻鍔熺巼鎺у埗闄愬埗
    if (Power_Estimate > 0.0f)
    {
        if (Power_Factor >= 1.0f)
        {
            // 鏃犻渶鍔熺巼鎺у埗
        }
        else
        {
            // 闇€瑕佸姛鐜囨帶鍒?

            // 鏍规嵁鍔熺巼浼拌鍏紡瑙ｄ竴鍏冧簩娆℃柟绋嬫眰鐢垫祦鍊?
            float a = Power_K_2;
            float b = Power_K_0 * Rx_Data.Now_Omega;
            float c = Power_A + Power_K_1 * Rx_Data.Now_Omega * Rx_Data.Now_Omega - Power_Factor * Power_Estimate;
            float delta, h;
            delta = b * b - 4 * a * c;
            if (delta < 0.0f)
            {
                // 鏃犺В
                Target_Current = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 涓や釜娼滃湪鐨勫彲琛岀數娴佸€? 鍙栫粷瀵瑰€兼渶灏忕殑閭ｄ釜
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((Target_Current > 0.0f && result_1 > 0.0f) || (Target_Current < 0.0f && result_1 < 0.0f))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
                else
                {
                    if (Math_Abs(result_1) < Math_Abs(result_2))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
            }
        }
    }
}

/**
 * @brief 鐢垫満鏁版嵁杈撳嚭鍒癈AN鎬荤嚎鍙戦€佺紦鍐插尯
 *
 */
void Class_Motor_DJI_GM6020::Output()
{
    Tx_Data[0] = (int16_t) Out >> 8;
    Tx_Data[1] = (int16_t) Out;
}

/**
 * @brief 鐢垫満鍒濆鍖?
 *
 * @param hcan CAN缂栧彿
 * @param __CAN_Rx_ID CAN ID
 * @param __Motor_DJI_Control_Method 鐢垫満鎺у埗鏂瑰紡, 榛樿瑙掑害
 * @param __Gearbox_Rate 鍑忛€熺鍑忛€熸瘮, 榛樿涓哄師瑁呭噺閫熺, 濡傛媶鍘诲噺閫熺鍒欒鍊艰涓?
 * @param __Current_Max 鏈€澶х數娴?
 */
void Class_Motor_DJI_C610::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, float __Gearbox_Rate, float __Current_Max)
{
    if (hcan->Instance == CAN1)
    {
        CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_Manage_Object = &CAN2_Manage_Object;
    }
    CAN_Rx_ID = __CAN_Rx_ID;
    Motor_DJI_Control_Method = __Motor_DJI_Control_Method;
    Gearbox_Rate = __Gearbox_Rate;
    Current_Max = __Current_Max;
    Tx_Data = allocate_tx_data(hcan, __CAN_Rx_ID);
}

/**
 * @brief CAN閫氫俊鎺ユ敹鍥炶皟鍑芥暟
 *
 * @param Rx_Data 鎺ユ敹鐨勬暟鎹?
 */
void Class_Motor_DJI_C610::CAN_RxCpltCallback(uint8_t *Rx_Data)
{
    // 婊戝姩绐楀彛, 鍒ゆ柇鐢垫満鏄惁鍦ㄧ嚎
    Flag += 1;

    Data_Process();
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂畾鏈熸娴嬬數鏈烘槸鍚﹀瓨娲?
 *
 */
void Class_Motor_DJI_C610::RTOS_100ms_Alive_Callback()
{
    // 鍒ゆ柇璇ユ椂闂存鍐呮槸鍚︽帴鏀惰繃鐢垫満鏁版嵁
    if (Flag == Pre_Flag)
    {
        // 鐢垫満鏂紑杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
    }
    else
    {
        // 鐢垫満淇濇寔杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂绠楀洖璋冨嚱鏁? 璁＄畻鍛ㄦ湡鍙栧喅浜庣數鏈哄弽棣堝懆鏈?
 *
 */
void Class_Motor_DJI_C610::RTOS_Calculate_Callback()
{
    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);

    Output();

    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

/**
 * @brief 鏁版嵁澶勭悊杩囩▼
 *
 */
void Class_Motor_DJI_C610::Data_Process()
{
    // 鏁版嵁澶勭悊杩囩▼
    int16_t delta_encoder;
    uint16_t tmp_encoder;
    int16_t tmp_omega, tmp_current;
    Struct_Motor_DJI_CAN_Rx_Data *tmp_buffer = (Struct_Motor_DJI_CAN_Rx_Data *) CAN_Manage_Object->Rx_Buffer.Data;

    // 澶勭悊澶у皬绔?
    Math_Endian_Reverse_16((void *) &tmp_buffer->Encoder_Reverse, (void *) &tmp_encoder);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Omega_Reverse, (void *) &tmp_omega);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Current_Reverse, (void *) &tmp_current);

    // 璁＄畻鍦堟暟涓庢€荤紪鐮佸櫒鍊?
    if (Rx_Data.First_Frame)
    {
        Rx_Data.Pre_Encoder = tmp_encoder;
        Rx_Data.Total_Round = 0;
        Rx_Data.First_Frame = false;
    }

    delta_encoder = tmp_encoder - Rx_Data.Pre_Encoder;
    if (delta_encoder < -Encoder_Num_Per_Round / 2)
    {
        // 姝ｆ柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round++;
    }
    else if (delta_encoder > Encoder_Num_Per_Round / 2)
    {
        // 鍙嶆柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round--;
    }
    Rx_Data.Total_Encoder = Rx_Data.Total_Round * Encoder_Num_Per_Round + tmp_encoder;

    // 璁＄畻鐢垫満鏈韩淇℃伅
    Rx_Data.Now_Angle = (float) Rx_Data.Total_Encoder / (float) Encoder_Num_Per_Round * 2.0f * PI / Gearbox_Rate;
    Rx_Data.Now_Omega = (float) tmp_omega * RPM_TO_RADPS / Gearbox_Rate;
    Rx_Data.Now_Current = tmp_current / Current_To_Out;
    Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;

    // 瀛樺偍棰勫淇℃伅
    Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 璁＄畻PID
 *
 */
void Class_Motor_DJI_C610::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
    {
        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.PID_Process();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        PID_Angle.Set_Target(Target_Angle);
        PID_Angle.Set_Now(Rx_Data.Now_Angle);
        PID_Angle.PID_Process();

        Target_Omega = PID_Angle.Get_Out();

        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.PID_Process();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    default:
    {
        Target_Current = 0.0f;

        break;
    }
    }
}

/**
 * @brief 鐢垫満鏁版嵁杈撳嚭鍒癈AN鎬荤嚎鍙戦€佺紦鍐插尯
 *
 */
void Class_Motor_DJI_C610::Output()
{
    Tx_Data[0] = (int16_t) Out >> 8;
    Tx_Data[1] = (int16_t) Out;
}

/**
 * @brief 鐢垫満鍒濆鍖?
 *
 * @param hcan CAN缂栧彿
 * @param __CAN_Rx_ID CAN ID
 * @param __Motor_DJI_Control_Method 鐢垫満鎺у埗鏂瑰紡, 榛樿閫熷害
 * @param __Gearbox_Rate 鍑忛€熺鍑忛€熸瘮, 榛樿涓哄師瑁呭噺閫熺, 濡傛媶鍘诲噺閫熺鍒欒鍊艰涓?
 * @param __Power_Limit_Status 鏄惁寮€鍚姛鐜囨帶鍒?
 * @param __Current_Max 鏈€澶х數娴?
 */
void Class_Motor_DJI_C620::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, float __Gearbox_Rate, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Current_Max)
{
    if (hcan->Instance == CAN1)
    {
        CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_Manage_Object = &CAN2_Manage_Object;
    }
    CAN_Rx_ID = __CAN_Rx_ID;
    Motor_DJI_Control_Method = __Motor_DJI_Control_Method;
    Power_Limit_Status = __Power_Limit_Status;
    Gearbox_Rate = __Gearbox_Rate;
    Current_Max = __Current_Max;
    Tx_Data = allocate_tx_data(hcan, __CAN_Rx_ID);
}

/**
 * @brief CAN閫氫俊鎺ユ敹鍥炶皟鍑芥暟
 *
 * @param Rx_Data 鎺ユ敹鐨勬暟鎹?
 */
void Class_Motor_DJI_C620::CAN_RxCpltCallback(uint8_t *Rx_Data)
{
    // 婊戝姩绐楀彛, 鍒ゆ柇鐢垫満鏄惁鍦ㄧ嚎
    Flag += 1;

    Data_Process();
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂畾鏈熸娴嬬數鏈烘槸鍚﹀瓨娲?
 *
 */
void Class_Motor_DJI_C620::RTOS_100ms_Alive_Callback()
{
    // 鍒ゆ柇璇ユ椂闂存鍐呮槸鍚︽帴鏀惰繃鐢垫満鏁版嵁
    if (Flag == Pre_Flag)
    {
        // 鐢垫満鏂紑杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        Motor_DJI_Control_Method = Motor_DJI_Control_Method_CURRENT;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        Target_Current = 0.0f;
    }
    else
    {
        // 鐢垫満淇濇寔杩炴帴
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂绠楀洖璋冨嚱鏁? 璁＄畻鍛ㄦ湡鍙栧喅浜庣數鏈哄弽棣堝懆鏈?
 *
 */
void Class_Motor_DJI_C620::RTOS_Calculate_Callback()
{
    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;
    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);

    // 璁＄畻鍔熺巼浼拌鍊?
    Power_Estimate = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current, Rx_Data.Now_Omega * Gearbox_Rate);

    Output();

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }
}

/**
 * @brief TIM瀹氭椂鍣ㄤ腑鏂姛鐜囨帶鍒跺杽鍚庤绠楀洖璋冨嚱鏁? 璁＄畻鍛ㄦ湡鍙栧喅浜庣數鏈哄弽棣堝懆鏈?
 *
 */
void Class_Motor_DJI_C620::RTOS_Power_Limit_After_Calculate_Callback()
{
    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Control();
    }

    Out = Target_Current * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);

    Output();

    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

/**
 * @brief 鏁版嵁澶勭悊杩囩▼
 *
 */
void Class_Motor_DJI_C620::Data_Process()
{
    // 鏁版嵁澶勭悊杩囩▼
    int16_t delta_encoder;
    uint16_t tmp_encoder;
    int16_t tmp_omega, tmp_current;
    Struct_Motor_DJI_CAN_Rx_Data *tmp_buffer = (Struct_Motor_DJI_CAN_Rx_Data *) CAN_Manage_Object->Rx_Buffer.Data;

    // 澶勭悊澶у皬绔?
    Math_Endian_Reverse_16((void *) &tmp_buffer->Encoder_Reverse, (void *) &tmp_encoder);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Omega_Reverse, (void *) &tmp_omega);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Current_Reverse, (void *) &tmp_current);

    // 璁＄畻鍦堟暟涓庢€荤紪鐮佸櫒鍊?
    if (Rx_Data.First_Frame)
    {
        Rx_Data.Pre_Encoder = tmp_encoder;
        Rx_Data.Total_Round = 0;
        Rx_Data.First_Frame = false;
    }

    delta_encoder = tmp_encoder - Rx_Data.Pre_Encoder;
    if (delta_encoder < -Encoder_Num_Per_Round / 2)
    {
        // 姝ｆ柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round++;
    }
    else if (delta_encoder > Encoder_Num_Per_Round / 2)
    {
        // 鍙嶆柟鍚戣浆杩囦簡涓€鍦?
        Rx_Data.Total_Round--;
    }
    Rx_Data.Total_Encoder = Rx_Data.Total_Round * Encoder_Num_Per_Round + tmp_encoder;

    // 璁＄畻鐢垫満鏈韩淇℃伅
    Rx_Data.Now_Angle = (float) Rx_Data.Total_Encoder / (float) Encoder_Num_Per_Round * 2.0f * PI / Gearbox_Rate;
    Rx_Data.Now_Omega = (float) tmp_omega * RPM_TO_RADPS / Gearbox_Rate;
    Rx_Data.Now_Current = tmp_current / Current_To_Out;
    Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;
    Rx_Data.Now_Power = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Rx_Data.Now_Current, Rx_Data.Now_Omega * Gearbox_Rate);

    // 瀛樺偍棰勫淇℃伅
    Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 璁＄畻PID
 *
 */
void Class_Motor_DJI_C620::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
    {
        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.PID_Process();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        PID_Angle.Set_Target(Target_Angle);
        PID_Angle.Set_Now(Rx_Data.Now_Angle);
        PID_Angle.PID_Process();

        Target_Omega = PID_Angle.Get_Out();

        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.PID_Process();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    default:
    {
        Target_Current = 0.0f;

        break;
    }
    }
}

/**
 * @brief 鍔熺巼鎺у埗绠楁硶, 淇敼鐢垫祦鐩爣鍊?
 *
 */
void Class_Motor_DJI_C620::Power_Limit_Control()
{
    // 鑻ュ姛鐜囦负姝ｅ垯鑰冭檻鍔熺巼鎺у埗闄愬埗
    if (Power_Estimate > 0.0f)
    {
        if (Power_Factor >= 1.0f)
        {
            // 鏃犻渶鍔熺巼鎺у埗
        }
        else
        {
            // 闇€瑕佸姛鐜囨帶鍒?
            float motor_omega = Rx_Data.Now_Omega * Gearbox_Rate;
            // 鏍规嵁鍔熺巼浼拌鍏紡瑙ｄ竴鍏冧簩娆℃柟绋嬫眰鐢垫祦鍊?
            float a = Power_K_2;
            float b = Power_K_0 * motor_omega;
            float c = Power_A + Power_K_1 * motor_omega * motor_omega - Power_Factor * Power_Estimate;
            float delta, h;
            delta = b * b - 4 * a * c;
            if (delta < 0.0f)
            {
                // 鏃犺В
                Target_Current = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 涓や釜娼滃湪鐨勫彲琛岀數娴佸€? 鍙栫粷瀵瑰€兼渶灏忕殑閭ｄ釜
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((Target_Current > 0.0f && result_1 > 0.0f) || (Target_Current < 0.0f && result_1 < 0.0f))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
                else
                {
                    if (Math_Abs(result_1) < Math_Abs(result_2))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
            }
        }
    }
}

/**
 * @brief 鐢垫満鏁版嵁杈撳嚭鍒癈AN鎬荤嚎鍙戦€佺紦鍐插尯
 *
 */
void Class_Motor_DJI_C620::Output()
{
    Tx_Data[0] = (int16_t) Out >> 8;
    Tx_Data[1] = (int16_t) Out;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/


