

#include "led_and_buzzer.h"


/**
 * @brief 初始化全部板级支持包引脚
 *
 * @param Status 各个状态的按位或
 */
void BSP_Init(uint8_t Status, float Buzzer_Rate)
{

    BSP_Set_Red_LED(static_cast<Enum_BSP_LED_Status>((Status & Bsp_Red_LED_ON) == 0 ? BSP_LED_Status_DISABLED : BSP_LED_Status_ENABLED));
    BSP_Set_Green_LED(static_cast<Enum_BSP_LED_Status>((Status & Bsp_Green_LED_ON) == 0 ? BSP_LED_Status_DISABLED : BSP_LED_Status_ENABLED));
    BSP_Set_Blue_LED(static_cast<Enum_BSP_LED_Status>((Status & Bsp_Blue_LED_ON) == 0 ? BSP_LED_Status_DISABLED : BSP_LED_Status_ENABLED));

    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);

    BSP_Set_PWM_Buzzer(Buzzer_Rate);
}

/**
 * @brief 获取红色LED
 *
 * @return Enum_BSP_LED_Status 状态
 */
Enum_BSP_LED_Status BSP_Get_Red_LED()
{
    return (static_cast<Enum_BSP_LED_Status>(HAL_GPIO_ReadPin(GPIOH, GPIO_PIN_12)));
}

/**
 * @brief 绿色LED
 *
 * @return Enum_BSP_LED_Status 状态
 */
Enum_BSP_LED_Status BSP_Get_Green_LED()
{
    return (static_cast<Enum_BSP_LED_Status>(HAL_GPIO_ReadPin(GPIOH, GPIO_PIN_11)));
}

/**
 * @brief 获取红色LED
 *
 * @return Enum_BSP_LED_Status 状态
 */
Enum_BSP_LED_Status BSP_Get_Blue_LED()
{
    return (static_cast<Enum_BSP_LED_Status>(HAL_GPIO_ReadPin(GPIOH, GPIO_PIN_10)));
}

/**
 * @brief 获取按键
 *
 * @return Enum_BSP_Key_Status 状态
 */
Enum_BSP_Key_Status BSP_Get_Key()
{
    static GPIO_PinState pre_key_status;
    GPIO_PinState key_status;
    Enum_BSP_Key_Status return_value = BSP_Key_Status_FREE;

    key_status = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);

    switch (pre_key_status)
    {
    case (GPIO_PIN_RESET):
        {
            switch (key_status)
            {
            case (GPIO_PIN_RESET):
                {
                    pre_key_status = key_status;
                    return_value = BSP_Key_Status_FREE;

                    break;
                }
            case (GPIO_PIN_SET):
                {
                    pre_key_status = key_status;
                    return_value = BSP_Key_Status_TRIG_FREE_TO_PRESSED;

                    break;
                }
            }

            break;
        }
    case (GPIO_PIN_SET):
        {
            switch (key_status)
            {
            case (GPIO_PIN_RESET):
                {
                    pre_key_status = key_status;
                    return_value = BSP_Key_Status_TRIG_PRESSED_TO_FREE;

                    break;
                }
            case (GPIO_PIN_SET):
                {
                    pre_key_status = key_status;
                    return_value = BSP_Key_Status_PRESSED;

                    break;
                }
            }

            break;
        }
    }

    return (return_value);
}

/**
 * @brief 设定红色LED
 *
 * @param Status 状态
 */
void BSP_Set_Red_LED(Enum_BSP_LED_Status Status)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_12, static_cast<GPIO_PinState>(Status));
}

/**
 * @brief 设定红色LED
 *
 * @param Status 状态
 */
void BSP_Set_Green_LED(Enum_BSP_LED_Status Status)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_11, static_cast<GPIO_PinState>(Status));
}

/**
 * @brief 设定红色LED
 *
 * @param Status 状态
 */
void BSP_Set_Blue_LED(Enum_BSP_LED_Status Status)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_10, static_cast<GPIO_PinState>(Status));
}

/**
 * @brief 设定蜂鸣器
 *
 * @param Rate 蜂鸣器响度占空比
 */
void BSP_Set_PWM_Buzzer(float Rate)
{
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_3, Rate * 250);
}
