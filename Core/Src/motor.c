#include "motor.h"
#include "stm32u5xx_hal.h"
#include "stm32u5xx_hal_tim.h"
#include "tim.h"

void Motor_Init(void)
{
    // Initialize motor control pins and settings here
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    HAL_Delay(3000); // Delay for 3 seconds
}


void Motor_SetSpeed(uint16_t left_speed, uint16_t right_speed)
{
    if(left_speed>500) left_speed = 500; // Limit speed to max 500
    if(left_speed<-500) left_speed = -500; // Limit speed to min -500
    if(right_speed>500) right_speed = 500; // Limit speed to max
    if(right_speed<-500) right_speed = -500; // Limit speed to min

    uint16_t left_pulse=ESC_STOP_PULSE+left_speed;
    uint16_t right_pulse=ESC_STOP_PULSE+right_speed;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, left_pulse);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, right_pulse);
}