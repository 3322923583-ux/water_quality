/**
 * @file water_quality.c
 * @brief 水质传感器数据处理模块
 * @details 用于处理多个水质传感器（pH、TDS、温度、浊度）的原始ADC数据
 *          并计算平均值以获得稳定的传感器读数
 */

#include "water_quality.h"
#include "adc.h"

/** 
 * @brief ADC采样数据缓冲区
 * @details 存储来自4个传感器的ADC原始数据
 *          每个采样周期有SENSOR_COUNT个通道的数据
 *          共ADC_SAMPLE_DEPTH个采样点
 */
uint16_t ADC_RxBuf[SENSOR_COUNT*ADC_SAMPLE_DEPTH];

/** 
 * @brief 水质数据结构体
 * @details 存放经过处理后的最终水质数据
 *          包含各传感器的原始值和转换值
 */
Water_Data_t Boat_WaterData={0};

/**
 * @brief 水质传感器初始化函数
 * @details 启动ADC的DMA转移，开始采集传感器数据
 * @return 无
 */
void WaterQuality_Init(void)
{
    // 启动ADC1的DMA转移功能
    // 将采集到的ADC数据自动转移到ADC_RxBuf缓冲区
    // 采集数据量为 SENSOR_COUNT * ADC_SAMPLE_DEPTH（4个通道 × 采样深度）
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_RxBuf, SENSOR_COUNT*ADC_SAMPLE_DEPTH);
}

/**
 * @brief 水质数据处理函数
 * @details 对ADC采集的原始数据进行处理：
 *          1. 计算每个传感器的ADC值累加和
 *          2. 计算各传感器的平均值以滤除噪声
 *          3. 将平均值存储到水质数据结构体中
 * 
 * @note 本函数应周期性调用，通常在FreeRTOS任务中使用
 * @return 无
 */
void WaterQuality_Process(void)
{
    // 定义累加和数组：
    // sum[0] - pH传感器的累加和
    // sum[1] - TDS(总溶解固体)传感器的累加和
    // sum[2] - 温度传感器的累加和
    // sum[3] - 浊度传感器的累加和
    uint32_t sum[SENSOR_COUNT] = {0};

    // 循环遍历所有ADC采样点
    for(int i=0; i<ADC_SAMPLE_DEPTH; i++)
    {
        // 从ADC缓冲区按行序读取数据
        // ADC_RxBuf的数据排列方式为：[S0_P0, S1_P0, S2_P0, S3_P0, S0_P1, S1_P1, ...]
        // 其中Sn表示第n个传感器，Pn表示第n个采样点
        
        sum[0] += ADC_RxBuf[i*SENSOR_COUNT + 0];  // 累加pH传感器数据
        sum[1] += ADC_RxBuf[i*SENSOR_COUNT + 1];  // 累加TDS传感器数据
        sum[2] += ADC_RxBuf[i*SENSOR_COUNT + 2];  // 累加温度传感器数据
        sum[3] += ADC_RxBuf[i*SENSOR_COUNT + 3];  // 累加浊度传感器数据
    }

    // 计算各传感器的平均值以降低噪声
    // 使用平均值可以提高测量的稳定性和准确性
    Boat_WaterData.pH_Raw = sum[0] / ADC_SAMPLE_DEPTH;
    Boat_WaterData.TDS_Raw = sum[1] / ADC_SAMPLE_DEPTH;
    Boat_WaterData.Temp_Raw = sum[2] / ADC_SAMPLE_DEPTH;
    Boat_WaterData.Turbidity_Raw = sum[3] / ADC_SAMPLE_DEPTH;
}