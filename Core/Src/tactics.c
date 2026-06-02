#include "tactics.h"
#include "vision.h"
#include "pid.h"
#include "motor.h"
#include "cmsis_os.h"

PID_Typedef Steer_PID;

// 新增：记录上一次看到排污口的时间 (用于防闪烁)
uint32_t Last_Target_Time = 0; 

void Tactics_Init(void)
{
    PID_Init(&Steer_PID, 0.5f, 0.01f, 0.1f, 300.0f, 30.0f);
}

void Tactics_Process(void)
{
    uint32_t current_time = HAL_GetTick(); // 获取当前系统毫秒数

    // ==========================================================
    // 第二优先级：视觉降维打击 (追击排污口) - 【把追击放到前面来！】
    // ==========================================================
    if (Boat_Vision.IsLocked == 1 && Boat_Vision.Target_Type == 1) 
    {
        Last_Target_Time = current_time; // 刷新看到目标的时间

        float steer_out = PID_Calc_Incremental(&Steer_PID, 0, Boat_Vision.X_Offset);
        
        float base_speed;
        if (Boat_Vision.AreaRatio > 40) {
            base_speed = 0; // 贴脸了，刹车！
        } else {
            base_speed = 150.0f; // 继续冲
        }
        
        Motor_SetSpeed((int16_t)(base_speed + steer_out), (int16_t)(base_speed - steer_out));
        Boat_Vision.UpdateFlag = 0;
        return; 
    }
    
    // ==========================================================
    // 第一优先级：生存本能 (智能避障) - 【变成备用逻辑】
    // ==========================================================
    // 只有当“当前没看到排污口”，且“过去 1 秒内也没看到排污口”时，才允许触发避障！
    // 这叫“冲刺锁死”：只要我盯上了排污口，哪怕它闪烁了一下，我也绝不轻易被墙壁吓退！
    if (Boat_Vision.IsLocked == 1 && Boat_Vision.Target_Type == 2) 
    {
        if ((current_time - Last_Target_Time) > 1000) 
        {
            if (Boat_Vision.AreaRatio > 20) 
            {
                if (Boat_Vision.X_Offset > 0) {
                    Motor_SetSpeed(-200, 200); 
                } else {
                    Motor_SetSpeed(200, -200); 
                }
                osDelay(400); 
                Boat_Vision.UpdateFlag = 0; 
                return; 
            }
        }
    }
    
    // ==========================================================
    // 第三优先级：化学盲搜兜底 (水质寻源)
    // ==========================================================
    Motor_SetSpeed(100, 100);
}