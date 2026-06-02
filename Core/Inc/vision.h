#ifndef VISION_H
#define VISION_H

#include "main.h"

typedef struct{
    uint8_t IsLocked; // 是否锁定目标
    int16_t X_Offset;       // 目标在图像中的X坐标
    uint8_t Target_Type;   // 目标类型（例如：1.排污口，2.墙壁或垃圾）
    uint8_t AreaRatio;    // 目标占图像的面积比例
    uint8_t UpdateFlag;     // 数据更新标志，外部读取后应清除
} VisionData_t;

extern VisionData_t Boat_Vision;

void Vision_Init(void);
void Vision_UART_IdleCallback(UART_HandleTypeDef *huart);

#endif /* VISION_H */