#ifndef PID_H
#define PID_H

#include "main.h"

typedef struct{
    float Kp; // 比例系数
    float Ki; // 积分系数
    float Kd; // 微分系数

    float Target; // 目标值
    float Measuer; // 积分累计值

    float error;
    float last_error;
    float prev_error;

    float output;
    float max_output; // 输出限幅
    float dead_zone;   // 死区范围
}PID_Typedef;

float PID_Calc_Incremental(PID_Typedef* pid, float target, float current_measure);
void PID_Init(PID_Typedef* pid, float Kp, float Ki, float Kd, float max_output, float dead_zone);


#endif /* PID_H */