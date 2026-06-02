#include "vision.h"
#include "usart.h"


VisionData_t Boat_Vision={0};

#define VIS_RX_BUF_SIZE 64
uint8_t Vision_RxBuf[VIS_RX_BUF_SIZE];

void Vision_Init(void)
{
    // 初始化视觉模块相关的硬件资源
    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, Vision_RxBuf, VIS_RX_BUF_SIZE);
   
}

static void Vision_Parse(uint8_t* data, uint16_t len)
{
    static uint8_t state = 0;
    static uint8_t frame_buf[7];
    static uint8_t frame_len = 0;
    static uint8_t checksum = 0;

    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];
        switch (state)
        {
            case 0: // 找帧头 0xAA
                if (byte == 0xAA) {
                    frame_buf[0] = byte;
                    frame_len = 1;
                    checksum = byte;
                    state = 1;
                }
                break;
            case 1: // 接收数据体 (4个字节: 锁定标志, X高, X低, 面积)
                frame_buf[frame_len++] = byte;
                checksum += byte;
                if (frame_len >= 5) state = 2;
                break;
            case 2: // 接收校验和
                frame_buf[5] = byte;
                state = 3;
                break;
            case 3: // 接收帧尾 0x55 并校验
                if (byte == 0x55 && checksum == frame_buf[5]) 
                {
                    Boat_Vision.IsLocked  = frame_buf[1];
                    Boat_Vision.Target_Type = frame_buf[2];
                    Boat_Vision.X_Offset  = (int16_t)((frame_buf[3] << 8) | frame_buf[4]);
                    Boat_Vision.AreaRatio = frame_buf[5];
                    Boat_Vision.UpdateFlag = 1;
                }
                state = 0; // 重置状态机
                break;
        }
    }

}

void Vision_UART_IdleCallback(UART_HandleTypeDef *huart)
{
    HAL_UART_DMAStop(&huart4);
    uint16_t rx_len = VIS_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx);
    if (rx_len > 0)
    {
        Vision_Parse(Vision_RxBuf, rx_len);
    }

    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, Vision_RxBuf, VIS_RX_BUF_SIZE);
}