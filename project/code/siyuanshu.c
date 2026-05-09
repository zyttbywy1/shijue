#include "zf_common_headfile.h"
#include "siyuanshu.h"
#include "math.h"

/* ------------------------------------------------------------------ */
/*  全局状态                                                            */
/* ------------------------------------------------------------------ */

// PI 控制器误差积分
static float I_ex = 0.0f, I_ey = 0.0f, I_ez = 0.0f;

// 单位四元数（初始姿态：水平静止）
float Q_info_q0 = 1.0f, Q_info_q1 = 0.0f,
      Q_info_q2 = 0.0f, Q_info_q3 = 0.0f;

// 欧拉角输出（单位：度）
float eulerAngle_pitch = 0.0f;
float eulerAngle_roll  = 0.0f;
float eulerAngle_yaw   = 0.0f;

// Mahony 滤波器增益
// kp：加速度计对陀螺仪的比例修正力度，越大收敛越快但越容易抖动
// ki：消除陀螺仪长期零偏漂移的积分增益，通常远小于 kp
static const float icm_kp = 1.0f;
static const float icm_ki = 0.005f;

// 陀螺仪零偏（由 gyroOffsetInit 计算）
float gx_offset = 0.0f, gy_offset = 0.0f, gz_offset = 0.0f;

// 滤波后的传感器数据（单位：g / rad·s⁻¹）
static float Angle_ax = 0.0f, Angle_ay = 0.0f, Angle_az = 0.0f;
static float Angle_gx = 0.0f, Angle_gy = 0.0f, Angle_gz = 0.0f;

/* ------------------------------------------------------------------ */
/*  快速平方根倒数（Quake III 算法）                                    */
/* ------------------------------------------------------------------ */
float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long  i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - halfx * y * y);   // 一次 Newton-Raphson 迭代
    return y;
}

/* ------------------------------------------------------------------ */
/*  陀螺仪零偏标定                                                      */
/*  上电静置后调用一次；期间设备必须保持静止                              */
/* ------------------------------------------------------------------ */
void gyroOffsetInit(void)
{
    gx_offset = 0.0f;
    gy_offset = 0.0f;
    gz_offset = 0.0f;

    // 等待陀螺仪上电稳定（至少 500 ms）
    system_delay_ms(500);

    const int   SAMPLES = 500;
    const float INV_N   = 1.0f / SAMPLES;

    for (int i = 0; i < SAMPLES; ++i)
    {
        imu660ra_get_gyro();
        gx_offset += (float)imu660ra_gyro_x;
        gy_offset += (float)imu660ra_gyro_y;
        gz_offset += (float)imu660ra_gyro_z;
        system_delay_ms(3);
    }

    gx_offset *= INV_N;
    gy_offset *= INV_N;
    gz_offset *= INV_N;
}

/* ------------------------------------------------------------------ */
/*  传感器数据读取与单位换算                                             */
/*  需在每个控制周期（delta_T）开始时调用                                */
/* ------------------------------------------------------------------ */
void icmGetValues(void)
{
    // ---- 加速度计 ----
    // 转换系数：LSB -> g（量程 ±4g，16-bit：1/8192 ≈ 0.0001220703）
    // 一阶低通滤波：alpha 越大越跟踪原始值，越小越平滑
    //   此处 alpha = 0.5 —— 带宽适中，既能滤毛刺又不过分滞后
    const float ALPHA     = 0.5f;
    const float ONE_ALPHA = 1.0f - ALPHA;
    const float ACC_SCALE = 0.0002441406f;  // 1/4096 (±8g 量程) 按实际量程修改

    Angle_ax = ALPHA * ((float)imu660ra_acc_x * ACC_SCALE) + ONE_ALPHA * Angle_ax;
    Angle_ay = ALPHA * ((float)imu660ra_acc_y * ACC_SCALE) + ONE_ALPHA * Angle_ay;
    Angle_az = ALPHA * ((float)imu660ra_acc_z * ACC_SCALE) + ONE_ALPHA * Angle_az;

    // ---- 陀螺仪 ----
    // 转换系数：LSB -> rad/s（量程 ±2000°/s，灵敏度 16.4 LSB/°/s）
    //   16.4 LSB/(°/s)  ->  1/16.4 * π/180 ≈ 0.001064194 rad/s per LSB
    const float GYRO_SCALE = 0.0010641938f;

    Angle_gx = ((float)imu660ra_gyro_x - gx_offset) * GYRO_SCALE;
    Angle_gy = ((float)imu660ra_gyro_y - gy_offset) * GYRO_SCALE;
    Angle_gz = ((float)imu660ra_gyro_z - gz_offset) * GYRO_SCALE;
}

/* ------------------------------------------------------------------ */
/*  Mahony AHRS 姿态解算                                               */
/*  基于互补滤波 + PI 控制器修正陀螺仪漂移                              */
/*  参考：Mahony et al., IEEE Trans. Automat. Contr., 2008             */
/* ------------------------------------------------------------------ */
void icmAHRSupdate(void)
{
    // ---------- 0. 读取当前四元数 ----------
    float q0 = Q_info_q0;
    float q1 = Q_info_q1;
    float q2 = Q_info_q2;
    float q3 = Q_info_q3;

    // ---------- 1. 归一化加速度计 ----------
    float ax = Angle_ax, ay = Angle_ay, az = Angle_az;

    float norm_sq = ax * ax + ay * ay + az * az;

    // 自由落体 / 传感器故障保护：模长接近 0 时跳过本帧
    if (norm_sq < 1e-6f)
        return;

    float norm = invSqrt(norm_sq);
    ax *= norm;
    ay *= norm;
    az *= norm;

    // ---------- 2. 由当前四元数估计重力方向（机体系） ----------
    // 旋转矩阵第三列（重力在机体系的投影），展开后仅需以下三项
    // vx = 2*(q1*q3 - q0*q2)
    // vy = 2*(q0*q1 + q2*q3)
    // vz = q0²- q1²- q2²+ q3²
    // 预计算乘积，避免重复运算
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q1q3 = q1 * q3;
    float q2q3 = q2 * q3;
    float q0q0 = q0 * q0;
    float q1q1 = q1 * q1;
    float q2q2 = q2 * q2;
    float q3q3 = q3 * q3;

    float vx = 2.0f * (q1q3 - q0q2);
    float vy = 2.0f * (q0q1 + q2q3);
    float vz = q0q0 - q1q1 - q2q2 + q3q3;

    // ---------- 3. 叉积误差（加速计观测 × 姿态估计） ----------
    float ex = ay * vz - az * vy;
    float ey = az * vx - ax * vz;
    float ez = ax * vy - ay * vx;

    // ---------- 4. PI 控制器补偿陀螺仪 ----------
    // 积分项：使用完整采样周期 delta_T（而非 halfT）
    I_ex += icm_ki * ex * delta_T;
    I_ey += icm_ki * ey * delta_T;
    I_ez += icm_ki * ez * delta_T;

    // 将 PI 输出叠加到陀螺仪测量值
    float gx = Angle_gx + icm_kp * ex + I_ex;
    float gy = Angle_gy + icm_kp * ey + I_ey;
    float gz = Angle_gz + icm_kp * ez + I_ez;

    // ---------- 5. 四元数微分方程（一阶 Runge-Kutta） ----------
    // 关键修复：全部使用更新前的旧四元数值参与积分
    float halfT = HALF_T;
    float dq0 = (-q1 * gx - q2 * gy - q3 * gz) * halfT;
    float dq1 = ( q0 * gx + q2 * gz - q3 * gy) * halfT;
    float dq2 = ( q0 * gy - q1 * gz + q3 * gx) * halfT;
    float dq3 = ( q0 * gz + q1 * gy - q2 * gx) * halfT;

    q0 += dq0;
    q1 += dq1;
    q2 += dq2;
    q3 += dq3;

    // ---------- 6. 四元数归一化 ----------
    norm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    Q_info_q0 = q0 * norm;
    Q_info_q1 = q1 * norm;
    Q_info_q2 = q2 * norm;
    Q_info_q3 = q3 * norm;

    // ---------- 7. 四元数 -> 欧拉角（ZYX 顺序，单位：度） ----------
    // 使用更新后的全局四元数，避免局部变量脏读
    float _q0 = Q_info_q0, _q1 = Q_info_q1,
          _q2 = Q_info_q2, _q3 = Q_info_q3;

    // pitch：asin 限幅在 [-1, 1] 防止 NaN
    float sinp = 2.0f * (_q0 * _q2 - _q1 * _q3);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    eulerAngle_pitch = asinf(sinp) * 57.29577951f;

    eulerAngle_roll = atan2f(2.0f * (_q2 * _q3 + _q0 * _q1),
                             1.0f - 2.0f * (_q1 * _q1 + _q2 * _q2))
                      * 57.29577951f;

    eulerAngle_yaw  = atan2f(2.0f * (_q1 * _q2 + _q0 * _q3),
                             1.0f - 2.0f * (_q2 * _q2 + _q3 * _q3))
                      * 57.29577951f;
}

/* ------------------------------------------------------------------ */
/*  显示函数（IPS200 屏幕）                                             */
/* ------------------------------------------------------------------ */
void imu660ra_euler_show(void)
{
    ips200_show_float(0,  0, eulerAngle_yaw,   3, 2);
    ips200_show_float(0, 16, eulerAngle_roll,  3, 2);
    ips200_show_float(0, 32, eulerAngle_pitch, 3, 2);
    ips200_show_int(80,  0, imu660ra_gyro_x, 5);
    ips200_show_int(80, 16, imu660ra_gyro_y, 5);
    ips200_show_int(80, 32, imu660ra_gyro_z, 5);
    ips200_show_int(80, 48, imu660ra_acc_x,  5);
    ips200_show_int(80, 64, imu660ra_acc_y,  5);
    ips200_show_int(80, 80, imu660ra_acc_z,  5);
}