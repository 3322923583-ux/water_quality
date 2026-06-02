#ifndef __WATER_QUALITY_H
#define __WATER_QUALITY_H

#include "main.h"

#define SENSOR_COUNT     4   // 传感器数量 (pH, TDS, Temp, Turbidity)
#define ADC_SAMPLE_DEPTH 50  // 每个通道的采样深度

// 定义一个结构体，存放最终干净的水质数据
typedef struct {
    uint16_t pH_Raw;
    uint16_t TDS_Raw;
    uint16_t Temp_Raw;
    uint16_t Turbidity_Raw;
} Water_Data_t;

extern Water_Data_t Boat_WaterData;

void WaterQuality_Init(void);
void WaterQuality_Process(void);

#endif