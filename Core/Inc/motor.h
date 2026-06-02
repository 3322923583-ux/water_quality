#ifndef MOTOR_H
#define MOTOR_H

#define ESC_STOP_PULSE      1500
#define ESC_MAX_FWD_PULSE   2000
#define ESC_MAX_REV_PULSE   1000

#include "main.h"
void Motor_Init(void);
void Motor_SetSpeed(uint16_t left_speed, uint16_t right_speed);



#endif /* MOTOR_H */