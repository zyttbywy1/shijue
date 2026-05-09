#include "isr.h"
#include "pid.h"
#include "zf_common_headfile.h"
#include <math.h>

#define DEG_TO_RAD 0.01745329251994329577f
#define ODOM_CM_PER_COUNT_X_BASE (100.0f / 20850.0f)
#define ODOM_CM_PER_COUNT_Y_BASE (ODOM_CM_PER_COUNT_X_BASE * (100.0f / 92.0f))
#define ODOM_CALIB_SCALE_X                                                     \
  (0.80f) /* X轴独立标定(闭环): 0.866 * (311/320) */ // 变大,给320跑的更短
#define ODOM_CALIB_SCALE_Y (0.904f) /* Y轴独立标定: 0.788 * (126/110) */
#define ODOM_CM_PER_COUNT_X (ODOM_CM_PER_COUNT_X_BASE * ODOM_CALIB_SCALE_X)
#define ODOM_CM_PER_COUNT_Y (ODOM_CM_PER_COUNT_Y_BASE * ODOM_CALIB_SCALE_Y)
#define ODOM_PERIOD_S 0.004f

#define START_LEFT_X_CM (15.0f)
#define START_RIGHT_X_CM (305.0f)
#define START_Y_CM (120.0f)

#define VEHICLE_LENGTH_CM (19.8f) /* 前后轴距 198mm */
#define VEHICLE_WIDTH_CM (17.8f)  /* 左右轮距 178mm */
#define FIELD_LENGTH_CM (320.0f)  /* 场地长 */
#define FIELD_WIDTH_CM (240.0f)   /* 场地宽 */

#ifndef START_ON_RIGHT
#define START_ON_RIGHT 0
#endif

float odom_raw_x_cm = (START_ON_RIGHT ? START_RIGHT_X_CM : START_LEFT_X_CM);
float odom_raw_y_cm = START_Y_CM;
float odom_x_cm = (START_ON_RIGHT ? START_RIGHT_X_CM : START_LEFT_X_CM);
float odom_y_cm = START_Y_CM;
float odom_x = (START_ON_RIGHT ? START_RIGHT_X_CM : START_LEFT_X_CM);
float odom_y = START_Y_CM;
float odom_vx = 0.0f;
float odom_vy = 0.0f;
float odom_omega = 0.0f;
float yaw_feedback_deg = 0.0f;
uint8 yaw_feedback_valid = 0;
static float yaw_cos_cache = 1.0f;
static float yaw_sin_cache = 0.0f;
static uint8 g_pose_use_external = 0u;
static uint8 g_pose_external_valid = 0u;
static float g_pose_external_x_cm = 0.0f;
static float g_pose_external_y_cm = 0.0f;

#define ODOM_SCALE_X (0.25f * ODOM_CM_PER_COUNT_X)
#define ODOM_SCALE_Y (0.25f * ODOM_CM_PER_COUNT_Y)

#define POS_CRUISE_SPEED_CM_S CFG_GOTO_CRUISE_SPEED
#define POS_SLOWDOWN_DIST_CM (50.0f)
#define POS_STOP_DIST_CM (3.0f)
#define GOTO_STOP_DIST_CM (2.5f)
#define POS_MIN_SPEED_CM_S CFG_GOTO_MIN_SPEED
#define POS_ACCEL_STEP_20MS_CM_S (4.5f)
#define POS_DECEL_STEP_20MS_CM_S (10.0f)
#define POS_TRACK_Y_GAIN (1.20f)

typedef struct {
  float x;
  float y;
} FieldPoint;

static uint8 g_field_test_inited = 0;
static uint8 g_field_test_done = 0;
static uint8 g_field_test_wp_idx = 0;
static uint32 g_field_test_last_10ms_tick = 0;
static float g_field_test_fix_yaw_deg = 0.0f;
static float g_field_test_origin_x_cm = 0.0f;
static float g_field_test_origin_y_cm = 0.0f;
static float g_field_test_cmd_speed_cm_s = 0.0f;
static float g_field_test_cmd_vx_global = 0.0f;
static float g_field_test_cmd_vy_global = 0.0f;
static FieldPoint g_field_test_wp[4];

static uint8 g_goto_inited = 0;
static uint32 g_goto_last_10ms_tick = 0;
static float g_goto_lock_yaw_deg = 0.0f;
static float g_goto_cruise_speed_cm_s = POS_CRUISE_SPEED_CM_S;
static float g_goto_cmd_speed_cm_s = 0.0f;
static float g_goto_cmd_vx_global = 0.0f;
static float g_goto_cmd_vy_global = 0.0f;
static uint8 g_goto_arrived = 0;

/* Yaw PID 在本文件后部带初始化定义，此处先前置声明供上方函数使用。 */
static PID_TypeDef yawPID;

#define YAW_TEST_STOP_ERR_DEG (2.0f)
#define YAW_TEST_OMEGA_LIMIT (160.0f)

static float NormalizeAngleDeg(float angle_deg) {
  if (angle_deg > 180.0f) {
    angle_deg -= 360.0f;
  } else if (angle_deg < -180.0f) {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

void MotionControl_SetStartPose(uint8 use_right_start) {
  float x0 = use_right_start ? START_RIGHT_X_CM : START_LEFT_X_CM;

  odom_raw_x_cm = x0;
  odom_raw_y_cm = START_Y_CM;
  odom_x_cm = x0;
  odom_y_cm = START_Y_CM;
  odom_x = x0;
  odom_y = START_Y_CM;
  odom_vx = 0.0f;
  odom_vy = 0.0f;
  odom_omega = 0.0f;
}

void MotionControl_UseExternalPose(uint8 enable) {
  g_pose_use_external = enable ? 1u : 0u;
  if (!g_pose_use_external) {
    g_pose_external_valid = 0u;
  }
}

void MotionControl_SetExternalPoseCm(float x_cm, float y_cm) {
  g_pose_external_x_cm = x_cm;
  g_pose_external_y_cm = y_cm;
  g_pose_external_valid = 1u;
}

void MotionControl_YawTestReset(void) {
  PID_Reset(&yawPID);
  MotionControl_Stop();
}

uint8 MotionControl_YawTestStep(float target_yaw_deg) {
  float yaw_now_deg = eulerAngle_yaw;
  float yaw_err = target_yaw_deg - yaw_now_deg;
  float omega_cmd;

  while (yaw_err > 180.0f)
    yaw_err -= 360.0f;
  while (yaw_err < -180.0f)
    yaw_err += 360.0f;

  if (fabsf(yaw_err) <= YAW_TEST_STOP_ERR_DEG) {
    MotionControl_Stop();
    return 1u;
  }

  omega_cmd = PID_Compute(&yawPID, target_yaw_deg, yaw_now_deg);
  if (omega_cmd > YAW_TEST_OMEGA_LIMIT)
    omega_cmd = YAW_TEST_OMEGA_LIMIT;
  if (omega_cmd < -YAW_TEST_OMEGA_LIMIT)
    omega_cmd = -YAW_TEST_OMEGA_LIMIT;

  InverseKinematics(0.0f, 0.0f, omega_cmd, target_speed);
  return 0u;
}

void InverseKinematics(float vx, float vy, float omega, float *speed) {
  if (speed == 0) {
    return;
  }

  speed[0] = vy - vx + omega; // RF
  speed[1] = vy + vx - omega; // LF
  speed[2] = vy - vx - omega; // LR
  speed[3] = vy + vx + omega; // RR
}

void ForwardKinematics(const float *speed, float *vx, float *vy, float *omega) {
  if ((speed == 0) || (vx == 0) || (vy == 0) || (omega == 0)) {
    return;
  }

  // 轮序: 0=RF 1=LF 2=LR 3=RR
  // 坐标: vx 右移为正, vy 前进为正, omega 逆时针为正
  *vy = 0.25f * (speed[0] + speed[1] + speed[2] + speed[3]);
  *vx = 0.25f * (-speed[0] + speed[1] - speed[2] + speed[3]);
  *omega = 0.25f * (speed[0] - speed[1] - speed[2] + speed[3]);
}

void ForwardKinematicsGlobal(const float *speed, float yaw_deg,
                             float *vx_global, float *vy_global, float *omega) {

  float vx_body = 0.0f;
  float vy_body = 0.0f;
  float omega_body = 0.0f;

  if ((vx_global == 0) || (vy_global == 0) || (omega == 0)) {
    return;
  }

  ForwardKinematics(speed, &vx_body, &vy_body, &omega_body);

  {
    float yaw_rad = yaw_deg * DEG_TO_RAD;
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);

    *vx_global = c * vx_body - s * vy_body;
    *vy_global = s * vx_body + c * vy_body;
    *omega = omega_body;
  }
}

void MotionControl_SetCurrentYawDeg(float yaw_deg) {
  yaw_feedback_deg = NormalizeAngleDeg(yaw_deg);
  yaw_feedback_valid = 1;

  {
    float yaw_rad = yaw_feedback_deg * DEG_TO_RAD;
    yaw_cos_cache = cosf(yaw_rad);
    yaw_sin_cache = sinf(yaw_rad);
  }
}

void CarPose_UpdateFromEncoder(void) {
  float w0 = speedget[0];
  float w1 = speedget[1];
  float w2 = speedget[2];
  float w3 = speedget[3];
  // 与 InverseKinematics 保持一致：x 向右为正，y 向前为正
  float body_dx_cm = (-w0 + w1 - w2 + w3) * ODOM_SCALE_X;
  float body_dy_cm = (w0 + w1 + w2 + w3) * ODOM_SCALE_Y;
  float world_dx_cm = body_dx_cm * yaw_cos_cache - body_dy_cm * yaw_sin_cache;
  float world_dy_cm = body_dx_cm * yaw_sin_cache + body_dy_cm * yaw_cos_cache;

  odom_raw_x_cm += world_dx_cm;
  odom_raw_y_cm += world_dy_cm;

  if (g_pose_use_external && g_pose_external_valid) {
    odom_x_cm = g_pose_external_x_cm;
    odom_y_cm = g_pose_external_y_cm;
  } else {
    odom_x_cm = odom_raw_x_cm;
    odom_y_cm = odom_raw_y_cm;
  }

  odom_x = odom_x_cm;
  odom_y = odom_y_cm;

  odom_vx = world_dx_cm / ODOM_PERIOD_S;
  odom_vy = world_dy_cm / ODOM_PERIOD_S;
  odom_omega = 0.25f * (w0 - w1 - w2 + w3) / ODOM_PERIOD_S;
}

void SetMotorPWM(int index, int16 pwm_duty) {
  // 限幅处理
  if (pwm_duty > 8000)
    pwm_duty = 8000;
  if (pwm_duty < -8000)
    pwm_duty = -8000;

  uint16 abs_duty = (pwm_duty >= 0) ? pwm_duty : -pwm_duty;

  switch (index) {
  case 0: // MOTOR1 - 1反
    if (pwm_duty >= 0) {
      gpio_set_level(MOTOR1_DIR, 0); // 正转
    } else {
      gpio_set_level(MOTOR1_DIR, 1); // 反转
    }
    pwm_set_duty(MOTOR1_PWM, abs_duty);
    break;

  case 1: // MOTOR2 - 1正
    if (pwm_duty >= 0) {
      gpio_set_level(MOTOR2_DIR, 1); // 正转
    } else {
      gpio_set_level(MOTOR2_DIR, 0); // 反转
    }
    pwm_set_duty(MOTOR2_PWM, abs_duty);
    break;

  case 2: // MOTOR3 - 1正
    if (pwm_duty >= 0) {
      gpio_set_level(MOTOR3_DIR, 1); // 正转
    } else {
      gpio_set_level(MOTOR3_DIR, 0); // 反转
    }
    pwm_set_duty(MOTOR3_PWM, abs_duty);
    break;

  case 3: // MOTOR4 - 1反
    if (pwm_duty >= 0) {
      gpio_set_level(MOTOR4_DIR, 0); // 正转
    } else {
      gpio_set_level(MOTOR4_DIR, 1); // 反转
    }
    pwm_set_duty(MOTOR4_PWM, abs_duty);
    break;

  default:
    break;
  }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     速度环控制函数（核心调试函数）
// 参数说明     target_speed: 4个轮子的目标速度数组
// 返回参数     void
// 使用示例     SpeedControl_Loop();  // 在定时中断中调用
// 备注信息     1. 先调用count_get()获取当前速度
//              2. 对每个轮子进行PID计算
//              3. 输出PWM控制电机
//-------------------------------------------------------------------------------------------------------------------
float target_speed[4] = {0, 0, 0, 0}; // 目标速度，可在外部设置
float output_pwm[4] = {0, 0, 0, 0};   // PID输出的PWM值

PID_TypeDef wheelPID[4] = {
    {18.0f, 2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f, 8000.0f}, // 轮子0
    {18.0f, 2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f, 8000.0f}, // 轮子1
    {18.0f, 2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f, 8000.0f}, // 轮子2
    {18.0f, 2.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f, 8000.0f}  // 轮子3
};

static PID_TypeDef yawPID = {.kp = 1.6f,
                             .ki = 0.01f,
                             .kd = 0.12f,
                             .output = 0.0f,
                             .integral = 0.0f,
                             .error_last = 0.0f,
                             .error_second_last = 0.0f,
                             .is_angle = 1,
                             .pid_mode = 1,
                             .integral_limit = 500.0f,
                             .output_limit = 110.0f};

void SpeedControl_Loop(void) {
  for (int i = 0; i < 4; i++) {
    output_pwm[i] = PID_Compute(&wheelPID[i], target_speed[i], speedget[i]);
    SetMotorPWM(i, (int16)output_pwm[i]);
  }
}

void MotionControl_Stop(void) {
  target_speed[0] = 0.0f;
  target_speed[1] = 0.0f;
  target_speed[2] = 0.0f;
  target_speed[3] = 0.0f;

  g_goto_cmd_speed_cm_s = 0.0f;
  g_goto_cmd_vx_global = 0.0f;
  g_goto_cmd_vy_global = 0.0f;
}

void MotionControl_GotoReset(float lock_yaw_deg) {
  g_goto_inited = 0;
  g_goto_arrived = 0;
  g_goto_lock_yaw_deg = lock_yaw_deg;
  g_goto_cmd_speed_cm_s = 0.0f;
  g_goto_cmd_vx_global = 0.0f;
  g_goto_cmd_vy_global = 0.0f;

  PID_Reset(&yawPID);
}

void MotionControl_SetGotoCruiseSpeed(float speed_cm_s) {
  if (speed_cm_s < POS_MIN_SPEED_CM_S) {
    g_goto_cruise_speed_cm_s = POS_MIN_SPEED_CM_S;
  } else {
    g_goto_cruise_speed_cm_s = speed_cm_s;
  }
}

uint8 MotionControl_GotoStep(float target_x_cm, float target_y_cm) {
  uint32 now_tick = pit_ch2_10ms_tick;

  if (!g_goto_inited) {
    g_goto_last_10ms_tick = now_tick;
    g_goto_inited = 1;
  }

  g_goto_arrived = 0;

  while ((uint32)(now_tick - g_goto_last_10ms_tick) >= 2u) {
    float target_speed_cm_s = 0.0f;
    float dx = 0.0f;
    float dy = 0.0f;
    float dist = 0.0f;

    g_goto_last_10ms_tick += 2u;

    dx = target_x_cm - odom_x_cm;
    dy = target_y_cm - odom_y_cm;
    dist = sqrtf(dx * dx + dy * dy);

    if (dist <= GOTO_STOP_DIST_CM) {
      g_goto_cmd_speed_cm_s = 0.0f;
      g_goto_cmd_vx_global = 0.0f;
      g_goto_cmd_vy_global = 0.0f;
      g_goto_arrived = 1;
      continue;
    }

    if (dist < POS_SLOWDOWN_DIST_CM) {
      float k = (dist - GOTO_STOP_DIST_CM) /
                (POS_SLOWDOWN_DIST_CM - GOTO_STOP_DIST_CM);
      if (k < 0.0f)
        k = 0.0f;
      if (k > 1.0f)
        k = 1.0f;
      target_speed_cm_s = POS_MIN_SPEED_CM_S +
                          (g_goto_cruise_speed_cm_s - POS_MIN_SPEED_CM_S) * k;
    } else {
      target_speed_cm_s = g_goto_cruise_speed_cm_s;
    }

    if (g_goto_cmd_speed_cm_s < target_speed_cm_s) {
      g_goto_cmd_speed_cm_s += POS_ACCEL_STEP_20MS_CM_S;
      if (g_goto_cmd_speed_cm_s > target_speed_cm_s) {
        g_goto_cmd_speed_cm_s = target_speed_cm_s;
      }
    } else if (g_goto_cmd_speed_cm_s > target_speed_cm_s) {
      g_goto_cmd_speed_cm_s -= POS_DECEL_STEP_20MS_CM_S;
      if (g_goto_cmd_speed_cm_s < target_speed_cm_s) {
        g_goto_cmd_speed_cm_s = target_speed_cm_s;
      }
    }

    if (dist > 0.001f) {
      float cmd_dx = dx;
      float cmd_dy = dy * POS_TRACK_Y_GAIN;
      float cmd_norm = sqrtf(cmd_dx * cmd_dx + cmd_dy * cmd_dy);
      if (cmd_norm < 0.001f) {
        cmd_norm = 0.001f;
      }
      g_goto_cmd_vx_global = cmd_dx / cmd_norm * g_goto_cmd_speed_cm_s;
      g_goto_cmd_vy_global = cmd_dy / cmd_norm * g_goto_cmd_speed_cm_s;
    } else {
      g_goto_cmd_vx_global = 0.0f;
      g_goto_cmd_vy_global = 0.0f;
    }
  }

  {
    float yaw_rad = g_goto_lock_yaw_deg * DEG_TO_RAD;
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);
    float yaw_now_deg = eulerAngle_yaw;
    float omega_cmd = PID_Compute(&yawPID, g_goto_lock_yaw_deg, yaw_now_deg);
    float body_vx = c * g_goto_cmd_vx_global + s * g_goto_cmd_vy_global;
    float body_vy = -s * g_goto_cmd_vx_global + c * g_goto_cmd_vy_global;

    InverseKinematics(body_vx, body_vy, omega_cmd, target_speed);
  }

  return g_goto_arrived;
}

void test_circle_around_field_reset(void) {
  g_field_test_inited = 0;
  g_field_test_done = 0;
  g_field_test_wp_idx = 0;
  g_field_test_cmd_speed_cm_s = 0.0f;
  g_field_test_cmd_vx_global = 0.0f;
  g_field_test_cmd_vy_global = 0.0f;
  g_field_test_origin_x_cm = 0.0f;
  g_field_test_origin_y_cm = 0.0f;

  PID_Reset(&yawPID);

  target_speed[0] = 0.0f;
  target_speed[1] = 0.0f;
  target_speed[2] = 0.0f;
  target_speed[3] = 0.0f;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     绕场测试函数：车固定朝向沿矩形路径绕场一周，车体侧边贴场地侧边
// 参数说明     void
// 返回参数     void
// 使用示例     在main循环中special_mode==3时调用
// 备注信息     车中心从(15,120)开始，固定yaw角，沿矩形路径绕场
//              车身尺寸：长19.8cm × 宽17.8cm
//              平滑加减速：加速度梯度 0.5cm/s²，避免速度环打滑
//-------------------------------------------------------------------------------------------------------------------
void test_circle_around_field(void) {
  uint32 now_tick = pit_ch2_10ms_tick;

  if (!g_field_test_inited) {
    g_field_test_fix_yaw_deg = eulerAngle_yaw;
    g_field_test_origin_x_cm = odom_x_cm;
    g_field_test_origin_y_cm = odom_y_cm;
    g_field_test_last_10ms_tick = now_tick;
    g_field_test_cmd_speed_cm_s = 0.0f;
    g_field_test_cmd_vx_global = 0.0f;
    g_field_test_cmd_vy_global = 0.0f;
    g_field_test_wp_idx = 0;
    g_field_test_done = 0;

    /* 以进入 mode 3 时的车中心为原点，按当前朝向的前/右方向生成矩形 */
    {
      float yaw_rad = g_field_test_fix_yaw_deg * DEG_TO_RAD;
      float c = cosf(yaw_rad);
      float s = sinf(yaw_rad);
      float forward_x = -s;
      float forward_y = c;
      float right_x = c;
      float right_y = s;
      float front_dist = 240.0f;
      float right_dist = 320.0f;

      g_field_test_wp[0].x = g_field_test_origin_x_cm + forward_x * front_dist;
      g_field_test_wp[0].y = g_field_test_origin_y_cm + forward_y * front_dist;

      g_field_test_wp[1].x = g_field_test_wp[0].x + right_x * right_dist;
      g_field_test_wp[1].y = g_field_test_wp[0].y + right_y * right_dist;

      g_field_test_wp[2].x = g_field_test_wp[1].x - forward_x * front_dist;
      g_field_test_wp[2].y = g_field_test_wp[1].y - forward_y * front_dist;

      g_field_test_wp[3].x = g_field_test_origin_x_cm;
      g_field_test_wp[3].y = g_field_test_origin_y_cm;
    }

    g_field_test_inited = 1;
  }

  while ((uint32)(now_tick - g_field_test_last_10ms_tick) >= 2u) {
    float target_speed = 0.0f;
    float dx = 0.0f;
    float dy = 0.0f;
    float dist = 0.0f;

    g_field_test_last_10ms_tick += 2u;

    if (g_field_test_done) {
      g_field_test_cmd_speed_cm_s = 0.0f;
      g_field_test_cmd_vx_global = 0.0f;
      g_field_test_cmd_vy_global = 0.0f;
      continue;
    }

    dx = g_field_test_wp[g_field_test_wp_idx].x - odom_x_cm;
    dy = g_field_test_wp[g_field_test_wp_idx].y - odom_y_cm;
    dist = sqrtf(dx * dx + dy * dy);

    if (dist <= POS_STOP_DIST_CM) {
      g_field_test_cmd_speed_cm_s = 0.0f;
      g_field_test_cmd_vx_global = 0.0f;
      g_field_test_cmd_vy_global = 0.0f;

      g_field_test_wp_idx++;
      if (g_field_test_wp_idx >= 4u) {
        g_field_test_done = 1;
      }
      continue;
    }

    if (dist < POS_SLOWDOWN_DIST_CM) {
      float k =
          (dist - POS_STOP_DIST_CM) / (POS_SLOWDOWN_DIST_CM - POS_STOP_DIST_CM);
      if (k < 0.0f)
        k = 0.0f;
      if (k > 1.0f)
        k = 1.0f;
      target_speed =
          POS_MIN_SPEED_CM_S + (POS_CRUISE_SPEED_CM_S - POS_MIN_SPEED_CM_S) * k;
    } else {
      target_speed = POS_CRUISE_SPEED_CM_S;
    }

    if (g_field_test_cmd_speed_cm_s < target_speed) {
      g_field_test_cmd_speed_cm_s += POS_ACCEL_STEP_20MS_CM_S;
      if (g_field_test_cmd_speed_cm_s > target_speed) {
        g_field_test_cmd_speed_cm_s = target_speed;
      }
    } else if (g_field_test_cmd_speed_cm_s > target_speed) {
      g_field_test_cmd_speed_cm_s -= POS_DECEL_STEP_20MS_CM_S;
      if (g_field_test_cmd_speed_cm_s < target_speed) {
        g_field_test_cmd_speed_cm_s = target_speed;
      }
    }

    if (dist > 0.001f) {
      float inv = 1.0f / dist;
      g_field_test_cmd_vx_global = dx * inv * g_field_test_cmd_speed_cm_s;
      g_field_test_cmd_vy_global = dy * inv * g_field_test_cmd_speed_cm_s;
    } else {
      g_field_test_cmd_vx_global = 0.0f;
      g_field_test_cmd_vy_global = 0.0f;
    }
  }

  {
    float yaw_rad = g_field_test_fix_yaw_deg * DEG_TO_RAD;
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);
    float cmd_target_yaw_deg = g_field_test_fix_yaw_deg;
    float yaw_now_deg = eulerAngle_yaw;
    float omega_cmd = PID_Compute(&yawPID, cmd_target_yaw_deg, yaw_now_deg);
    float body_vx =
        c * g_field_test_cmd_vx_global + s * g_field_test_cmd_vy_global;
    float body_vy =
        -s * g_field_test_cmd_vx_global + c * g_field_test_cmd_vy_global;

    InverseKinematics(body_vx, body_vy, omega_cmd, target_speed);
  }
}

