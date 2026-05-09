#include "zf_common_headfile.h"

float PID_Compute(PID_TypeDef *pid, float setpoint, float measured)
{
    float error = setpoint - measured;

    if(pid->is_angle)
    {
        while (error > 180.0f)
            error -= 360.0f;
        while (error < -180.0f)
            error += 360.0f;
    }

    if(pid->pid_mode == 0)
    {
        float delta = pid->kp * (error - pid->error_last)
                      + pid->ki * error
                      + pid->kd * (error - 2.0f * pid->error_last + pid->error_second_last);

        pid->output += delta;
    }
    else
    {
        pid->integral += error;

        /* Anti-windup: 积分限幅 */
        if (pid->integral_limit > 0.0f)
        {
            if (pid->integral > pid->integral_limit)
                pid->integral = pid->integral_limit;
            if (pid->integral < -pid->integral_limit)
                pid->integral = -pid->integral_limit;
        }

        pid->output = pid->kp * error
                    + pid->ki * pid->integral
                    + pid->kd * (error - pid->error_last);
    }

    /* 输出限幅 */
    if (pid->output_limit > 0.0f)
    {
        if (pid->output > pid->output_limit)
            pid->output = pid->output_limit;
        if (pid->output < -pid->output_limit)
            pid->output = -pid->output_limit;
    }

    pid->error_second_last = pid->error_last;
    pid->error_last = error;

    return pid->output;
}

void PID_Reset(PID_TypeDef *pid)
{
    pid->output = 0.0f;
    pid->integral = 0.0f;
    pid->error_last = 0.0f;
    pid->error_second_last = 0.0f;
}