#ifndef _PID_H_
#define _PID_H_

#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float output;
    float integral;
    float error_last;
    float error_second_last;
    uint8_t is_angle;      // 0 表示普通PID, 1 表示角度PID
    uint8_t pid_mode;      // 0 表示增量式PID, 1 表示位置式PID
    float integral_limit;  // 积分限幅 (>0 生效, 0=不限)
    float output_limit;    // 输出限幅 (>0 生效, 0=不限)
} PID_TypeDef;

float PID_Compute(PID_TypeDef *pid, float setpoint, float measured);
void  PID_Reset(PID_TypeDef *pid);


#endif // _PID_H_