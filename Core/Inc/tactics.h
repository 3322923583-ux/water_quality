#ifndef __TACTICS_H
#define __TACTICS_H

#include "main.h"

// 初始化战术大脑 (主要是初始化 PID)
void Tactics_Init(void);

// 战术核心状态机 (在 FreeRTOS 中以 100Hz 循环调用)
void Tactics_Process(void);

#endif