#ifndef CONTROL_H
#define CONTROL_H

#include "pid.h"

#define MOTOR1_DIR (D13) // 右前
#define MOTOR1_PWM (PWM1_MODULE0_CHA_D12)
#define MOTOR2_DIR (D1) // 左前
#define MOTOR2_PWM (PWM1_MODULE3_CHA_D0)
#define MOTOR3_DIR (D17) // 左后
#define MOTOR3_PWM (PWM1_MODULE2_CHA_D16)
#define MOTOR4_DIR (D15) // 右后(映射到原3号接口)
#define MOTOR4_PWM (PWM1_MODULE1_CHA_D14)

#define encode_1 QTIMER2_ENCODER1
#define encode_2 QTIMER1_ENCODER1
#define encode_3 QTIMER3_ENCODER1
#define encode_4 QTIMER3_ENCODER2

/* ========================================================================= */
/*                          全局速度配置区 (统一调速)                        */
/* ========================================================================= */

/* 1. 点到点直线移动速度 (所有导航统一使用 GotoStep) */
#define CFG_GOTO_CRUISE_SPEED (65.0f)

/* 2. 点到点减速最低速度 */
#define CFG_GOTO_MIN_SPEED (22.0f)

/* ========================================================================= */

extern float target_speed[4];
extern float odom_raw_x_cm;
extern float odom_raw_y_cm;
extern float odom_x_cm;
extern float odom_y_cm;
extern float odom_x;
extern float odom_y;
extern float odom_vx;
extern float odom_vy;
extern float odom_omega;
extern float yaw_feedback_deg;
extern uint8 yaw_feedback_valid;
extern PID_TypeDef wheelPID[4];
void InverseKinematics(float vx, float vy, float omega, float *speed);
void ForwardKinematics(const float *speed, float *vx, float *vy, float *omega);
void ForwardKinematicsGlobal(const float *speed, float yaw_deg,
                             float *vx_global, float *vy_global, float *omega);
void CarPose_UpdateFromEncoder(void);
void MotionControl_SetStartPose(uint8 use_right_start);
void MotionControl_SetCurrentYawDeg(float yaw_deg);
void MotionControl_UseExternalPose(uint8 enable);
void MotionControl_SetExternalPoseCm(float x_cm, float y_cm);
void MotionControl_YawTestReset(void);
uint8 MotionControl_YawTestStep(float target_yaw_deg);
void SpeedControl_Loop(void);
void MotionControl_Stop(void);
void MotionControl_GotoReset(float lock_yaw_deg);
uint8 MotionControl_GotoStep(float target_x_cm, float target_y_cm);
void MotionControl_SetGotoCruiseSpeed(float speed_cm_s);
void test_circle_around_field_reset(void);
void test_circle_around_field(void);

#endif // CONTROL_H
