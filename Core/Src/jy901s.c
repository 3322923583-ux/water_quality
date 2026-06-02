/**
 * @file jy901s.c
 * @brief JY901S IMU 传感器驱动（接收与解析）
 *
 * 本文件负责通过 UART+DMA 接收 JY901S 模块发送的数据帧，
 * 并解析姿态数据（Roll/Pitch/Yaw）到全局 `Boat_IMU` 结构中。
 */

#include "jy901s.h"
#include "stm32u5xx_hal_uart_ex.h"
#include "tim.h"
#include "usart.h"
#include <stdint.h>

/**
 * @brief 全局IMU数据结构
 * @note 由解析函数更新，外部读取后应检查 `UpdateFlag` 标志
 */
IMU_Data_t Boat_IMU={0};


// 接收缓冲区配置
#define RX_BUF_SIZE 128
/**
 * @brief UART DMA 接收缓冲区
 * @details DMA 会将串口接收到的数据推送到此缓冲区，
 *          在空闲回调中计算接收长度并解析有效数据。
 */
uint8_t JY901S_RxBuf[RX_BUF_SIZE];


/**
 * @brief 初始化 JY901S 模块的数据接收
 * @details 使用 HAL 的 `HAL_UARTEx_ReceiveToIdle_DMA` 启动 UART 到 IDLE 的 DMA 接收，
 *          使能在串口空闲时触发回调处理收到的数据。
 */
void JY901S_Init(void)
{
    // 启动 UART2 的 DMA 接收（接收到 IDLE 时停止并触发回调）
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, JY901S_RxBuf, RX_BUF_SIZE);
}


/**
 * @brief 解析 JY901S 数据帧（内部函数）
 * @param data 指向接收缓冲区的指针
 * @param len  有效数据长度
 *
 * 解析状态机说明：
 * - 帧格式以 0x55 起始，第二字节表示数据类型（0x51/0x52/0x53 等）
 * - 当第二字节为 0x53 时，表示姿态数据帧，按低字节在前的方式解析
 * - 本实现只处理姿态帧（0x53），并做简单的校验和验证
 */
static void JY901S_Parse(uint8_t* data, uint16_t len)
{
    // 状态机变量：用于逐字节组帧
    static uint8_t state = 0;
    static uint8_t frame_buf[11];   // 存放一帧完整数据（长度固定为11字节）
    static uint8_t frame_len = 0;
    static uint8_t checksum = 0;

    for(uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        switch (state) {
            case 0:
                // 寻找帧起始字节 0x55
                if (byte == 0x55)
                {
                    frame_buf[0] = byte;
                    frame_len = 1;
                    checksum = byte;
                    state = 1;
                }
                break;

            case 1:
                // 第二字节用于区分帧类型（例如 0x53 姿态）
                if (byte == 0x53)
                {
                    frame_buf[1] = byte;
                    frame_len = 2;
                    checksum += byte;
                    state = 2; // 进入读取数据阶段（姿态帧长度为固定值）
                }
                else if (byte == 0x51 || byte == 0x52)
                {
                    // 其他帧类型：保留结构但直接跳到结束校验处理（若需可扩展解析）
                    frame_buf[1] = byte;
                    frame_len = 2;
                    checksum += byte;
                    state = 3;
                }
                else
                {
                    // 非法第二字节，重置状态机
                    state = 0;
                }
                break;

            case 2:
                // 继续读取数据字节，直到接近帧尾
                frame_buf[frame_len++] = byte;
                checksum += byte;
                if (frame_len >= 10)
                {
                    // 数据部分读取完毕，下一字节为校验和
                    state = 3;
                }
                break;

            case 3:
                // 校验和字节到达，放到 frame_buf[10]
                frame_buf[10] = byte;
                // 如果校验和匹配，则根据帧类型进行解析
                if (checksum == byte)
                {
                    if (frame_buf[1] == 0x53)
                    {
                        // 解析姿态数据（Roll/Pitch/Yaw），注意低字节先传输
                        short roll_raw  = (short)((frame_buf[3] << 8) | frame_buf[2]);
                        short pitch_raw = (short)((frame_buf[5] << 8) | frame_buf[4]);
                        short yaw_raw   = (short)((frame_buf[7] << 8) | frame_buf[6]);

                        // JY901S 的原始值以 [-32768,32767] 映射到 [-180,180] 度
                        Boat_IMU.Roll  = (float)roll_raw  / 32768.0f * 180.0f;
                        Boat_IMU.Pitch = (float)pitch_raw / 32768.0f * 180.0f;
                        Boat_IMU.Yaw   = (float)yaw_raw   / 32768.0f * 180.0f;

                        // 标记数据已更新，外部读取后可清零该标志
                        Boat_IMU.UpdateFlag = 1;
                    }
                }
                // 无论是否成功解析，都回到初始状态准备下一帧
                state = 0;
                break;
        }
    }
}


/**
 * @brief UART 空闲中断回调（用于处理 DMA 接收完成的数据）
 * @param huart 指向触发回调的 UART 句柄
 *
 * 当串口检测到空闲（IDLE）时，HAL 将停止 DMA 并调用此回调，
 * 回调中计算本次接收到的数据长度并调用解析函数，随后重新启动 DMA 接收。
 */
void JY901S_UART_IdleCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        // 停止 DMA 以便计算已接收字节数
        HAL_UART_DMAStop(&huart2);

        // 计算已接收长度：缓冲区大小减去 DMA 剩余计数
        uint16_t rx_len = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);

        if (rx_len > 0)
        {
            // 解析本次接收的数据
            JY901S_Parse(JY901S_RxBuf, rx_len);
        }

        // 重新启动到 IDLE 的 DMA 接收，准备接收下一次数据
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, JY901S_RxBuf, RX_BUF_SIZE);
    }
}

