/**
 * @file pid.c
 * @brief 增量式 PID 控制器实现
 *
 * @details
 * 该文件实现增量式（差分形式）PID 控制算法，适用于电机速度、转向等
 * 需要增量控制并累计输出的场景。增量式PID直接计算本次输出相较于上次的
 * 增量，从而减少积分项引起的累积误差问题并便于与死区和饱和限制配合使用。
 */

#include "pid.h"

/**
 * @brief 初始化 PID 结构体
 * @param pid 指向要初始化的 PID_Typedef 结构体
 * @param Kp 比例系数
 * @param Ki 积分系数（在增量形式中为每次误差乘以 Ki）
 * @param Kd 微分系数（对误差的二阶差分加权）
 * @param max_output 输出饱和上限（绝对值）
 * @param dead_zone 死区宽度（在小输出时抑制微小控制指令）
 *
 * @note 该函数仅初始化内部参数和历史状态，不启动控制环路。
 */
void PID_Init(PID_Typedef* pid, float Kp, float Ki, float Kd, float max_output, float dead_zone)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->Target = 0.0f;
    pid->Measuer = 0.0f;    // 注意：源代码中拼写为 Measuer，保留该字段名以兼容结构体定义
    pid->error = 0.0f;
    pid->last_error = 0.0f; // 上一次误差（e[k-1]）
    pid->prev_error = 0.0f; // 上上次误差（e[k-2]）
    pid->output = 0.0f;     // 累计输出（增量形式中保存上一次输出值）
    pid->max_output = max_output;
    pid->dead_zone = dead_zone;
}


/**
 * @brief 增量式 PID 计算函数
 * @param pid 指向 PID 控制器结构体
 * @param current_measure 当前测量值（被控量）
 * @param target 目标设定值
 * @return 经过死区与饱和处理后的控制量
 *
 * @details
 * 采用增量（差分）形式：
 *  Δu[k] = Kp*(e[k]-e[k-1]) + Ki*e[k] + Kd*(e[k]-2*e[k-1]+e[k-2])
 *  u[k] = u[k-1] + Δu[k]
 *
 * 其中 e[k] = target - current_measure。
 * 函数还实现了一个小范围的死区（当输出绝对值<=0.5时置零），
 * 并在输出方向上加入 `dead_zone` 补偿以克服机械或电气系统的静摩擦/起始滞后，
 * 最后进行输出饱和到 `±max_output`。
 */
float PID_Calc_Incremental(PID_Typedef* pid, float target, float current_measure)
{
    // 计算当前误差 e[k]
    pid->error = target - current_measure;

    // 增量式 PID 各项计算：
    // 比例项使用误差差分 e[k]-e[k-1]
    float p_term = pid->Kp * (pid->error - pid->last_error);
    // 积分项在增量形式中直接使用当前误差（无累加到单独积分状态）
    float i_term = pid->Ki * pid->error;
    // 微分项使用二阶差分 e[k]-2*e[k-1]+e[k-2]
    float d_term = pid->Kd * (pid->error - 2.0f * pid->last_error + pid->prev_error);

    // 累计输出（增量形式将 Δu 加到上一次的输出上）
    pid->output += p_term + i_term + d_term;

    // 更新历史误差：为下一次计算保存 e[k-1] 和 e[k-2]
    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;

    // 读取当前计算出的输出值（待死区与饱和处理）
    float output = pid->output;

    // 输出死区处理与方向性补偿：
    // - 若输出绝对值大于0.5，则认为需要驱动，给出一个方向性的 dead_zone 补偿
    // - 若输出绝对值≤0.5，则认为输出很小，认为处于静止区，直接置零
    if (output > 0.5f)
    {
        // 向正方向增加死区补偿，帮助克服静摩擦或启动阈值
        output += pid->dead_zone;
    }
    else if (output < -0.5f)
    {
        // 向负方向减去死区补偿
        output -= pid->dead_zone;
    }
    else
    {
        // 输出太小，认为不需要动作，置零以避免抖动
        output = 0.0f;
    }

    // 输出饱和限制，避免超出允许范围
    if (output > pid->max_output) output = pid->max_output;
    if (output < -pid->max_output) output = -pid->max_output;

    return output;

}