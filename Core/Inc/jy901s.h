#ifndef __JY901S_H
#define __JY901S_H

#include "main.h"

typedef struct
{
    float Yaw;   // 航向角
    float Pitch; // 俯仰角
    float Roll;  // 横滚角
    uint8_t UpdateFlag; // 状态字

}IMU_Data_t;

extern IMU_Data_t Boat_IMU;

void JY901S_Init(void);
//void JY901S_Parse(uint8_t* data, uint16_t len);
void JY901S_UART_IdleCallback(UART_HandleTypeDef *huart);


#endif /* __JY901S_H */