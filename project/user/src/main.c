/*********************************************************************************************************************
 * RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官???SDK
 * 接口的第三方开源库 Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 RT1064DVL6A 开源库的一部分
 *
 * RT1064DVL6A 开源库 是免费软???
 * 您可以根据自由软件基金会发布???GPL（GNU General Public License，即
 * GNU通用公共许可证）的条??????GPL 的第3版（???
 * GPL3.0）或（您选择的）任何后来的版本，重新发布???或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参???GPL
 *
 * 您应该在收到本开源库的同时收到一???GPL 的副???
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明???
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版???
 * 许可申明英文版在 libraries/doc 文件夹下???GPL3_permission_statement.txt
 * 文件???许可证副本在 libraries 文件夹下 即该文件夹下???LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明???
 *
 * 文件名称          main
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环???         IAR 8.32.4 or MDK 5.33
 * 适用平台          RT1064DVL6A
 * 店铺链接          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作???               备注
 * 2022-09-21        SeekFree            first version
 ********************************************************************************************************************/

#include "isr.h"
#include "sokoban_solver.h"
#include "task_manager.h"
#include "uart.h"
#include "zf_common_headfile.h"

// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一???关闭上面所有打开的文???
// 第二???project->clean  等待下方进度条走???

// 本例程是开源库移植用空工程

#define TEST_MAP_W 16
#define TEST_MAP_H 12
#define TEST_PLAYER_X 6
#define TEST_PLAYER_Y 5
#define SCREEN_W 320
#define SCREEN_H 240
#define FIELD_W_CM 320.0f
#define FIELD_H_CM 240.0f
#define CELL_W_CM (FIELD_W_CM / (float)TEST_MAP_W)
#define CELL_H_CM (FIELD_H_CM / (float)TEST_MAP_H)
#define GRID_ORIGIN_X_CM 0.0f
#define GRID_ORIGIN_Y_CM 0.0f
#define GRID_CELL_CENTER_X_CM (CELL_W_CM * 0.5f)
#define GRID_CELL_CENTER_Y_CM (CELL_H_CM * 0.5f)
#define SOLVER_EXEC_MAX_MOVES 4096u

#define RUN_STAGE_IDLE 0u
#define RUN_STAGE_GOTO_PLAYER 1u
#define RUN_STAGE_RUN_PATH 2u
#define RUN_STAGE_DONE 3u
#define RUN_STAGE_ERR_PLAN 4u
#define RUN_STAGE_ERR_BOUNDS 5u

#define MODE2_GOTO_GRID_X 4u
#define MODE2_GOTO_GRID_Y 6u

#define MODE2_STAGE_GOTO_46 0u
#define MODE2_STAGE_WAIT_MAP 1u
#define MODE2_STAGE_SOLVE 2u
#define MODE2_STAGE_RUN 3u
#define MODE2_STAGE_DONE 4u
#define MODE2_STAGE_ERR_RX 5u
#define MODE2_STAGE_ERR_PARSE 6u

#define MODE2_FAIL_NONE 0u
#define MODE2_FAIL_WAIT_MAP_TIMEOUT 21u
#define MODE2_FAIL_MAP_INCOMPLETE 22u
#define MODE2_FAIL_BUILD_LEVEL 23u
#define MODE2_FAIL_SOLVER_RET 30u


/* 编码器积分补偿窗口：单位毫秒???
 * 如果融合位置偏“落后”导致车实际冲过头，优先尝试把这个值调大；
 * 如果融合位置偏“超前”导致车提早停，再把这个值调小???*/
#define ODOM_FUSE_DELAY_MS_DEFAULT 340u
#define ODOM_FUSE_DELAY_MAX_MS 500u
#define ODOM_FUSE_TICK_MS 10u
#define ODOM_FUSE_DELAY_MAX_TICKS (ODOM_FUSE_DELAY_MAX_MS / ODOM_FUSE_TICK_MS)
#define VISION_FRESH_MAX_MS 150u
#define VISION_STALE_MAX_MS 300u
#define VIS_WALL_GOTO_SPEED  28.0f  /* 贴墙通道内 GotoStep 巡航限速 (cm/s) */

/* 视觉位置 EMA 平滑滤波时间常数 (ms)
 * 越大越平滑但延迟越高；0=不滤波 */
#define VIS_FILT_TAU_MS  60.0f

/* ================================================================
 * 手动测试地图开???
 * ================================================================
 *   USE_MANUAL_MAP = 1  ??? 使用下面硬编码的 ASCII 地图（不需要上位机???
 *   USE_MANUAL_MAP = 0  ??? 正常流程，等待上位机串口回传地图
 *
 *  字符说明???
 *   '#' = ???   '-' = 空地   '.' = 目标???
 *   '$' = 箱子   '@' = 玩家   '*' = 炸弹
 *
 *  注意：地图固???16 ???× 12 行，四周必须???'#' 围墙???
 *  玩家 '@' 只能出现一次。测试时把小车放???'@' 对应的物理位置???
 * ================================================================ */
#define USE_MANUAL_MAP 0

#if USE_MANUAL_MAP
/* ---- 任务1 测试地图（目标点同一行，普通推箱子???--- */
// static const char *g_test_map[TEST_MAP_H] = {
//     "################", "#--------------#", "#--$-$-$-------#",
//     "#--------------#", "#--...------@--#", "#--------------#",
//     "#--------------#", "#--------------#", "#--------------#",
//     "#--------------#", "#--------------#", "################"};

/* ---- 任务2 测试地图（目标点分散，图案匹配）---- */
// static const char *g_test_map[TEST_MAP_H] = {
//     "################", "#-#------------#", "#.#*$----#####-#",
//     "##-------##--#-#", "#-####---#-###-#", "#----#########-#",
//     "#------------#-#", "#----@------##-#", "#--------------#",
//     "#-----####-----#", "#--------------#", "################"};

static const char *g_test_map[TEST_MAP_H] = {
    "################", "#-#------------#", "#-.------#####-#",
    "##-###---#---#-#", "#-@--#---#.#-#-#", "#----#####.#-#-#",
    "#-------$--$-#-#", "#-----------##-#", "#-$------------#",
    "#-----####-----#", "#--------------#", "################"};
/* ---- 任务3 测试地图（目标点分散 + 炸弹 '*'???--- */
// static const char *g_test_map[TEST_MAP_H] = {
//     "################", "#-#---*--------#", "#.#----$-#####-#",
//     "##---#---##--#-#", "#-####---#-###-#", "#----#########-#",
//     "#------------#*#", "#----@------##-#", "#--------------#",
//     "#-----####-----#", "#--------------#", "################"};
#endif

/* ================================================================
 * Fusion Delay Calibration  (special_mode=2, C5=LOW)
 * ================================================================
 * 静态阶段：采集20帧视觉，测帧率/抖动/位置噪声
 * 动态阶段：+X/-X/+Y/-Y各一次，测编码器vs视觉的启动/停止延迟
 * ================================================================ */
#define CALD_DIRS        4u
#define CALD_DIST_CM     60.0f    /* 每次移动距离 */
#define CALD_THRESH_CM   3.0f     /* 位移检测阈值 */
#define CALD_SETTLE_T    50u      /* 静置500ms (10ms tick) */
#define CALD_STABLE_T    30u      /* 视觉判稳300ms */
#define CALD_DYN_TIMEOUT 200u     /* 动态超时2s */
#define CALD_VIS_TIMEOUT 800u     /* 视觉超时8s */
#define CALD_PAUSE_T     30u      /* 换向间隔300ms */
#define CALD_SPEED_CM_S  60.0f
#define CALD_STAT_N      20u      /* 静态采样帧数 */
#define CALD_ODOM_HIST_N 81u      /* 10ms * 81 = about 800ms history */

/* 状态定义 */
#define CALD_GOTO       0u   /* 导航到标定点 */
#define CALD_STAT_WAIT  1u   /* 等首帧视觉 */
#define CALD_STAT_COL   2u   /* 采集静态帧（帧率/抖动/噪声）*/
#define CALD_SETTLE     3u   /* 静置记录动态基线 */
#define CALD_GO         4u   /* 设定目标，启动运动 */
#define CALD_RUNNING    5u   /* 检测启动延迟 */
#define CALD_VIS_STOP   6u   /* 检测停止延迟（视觉判稳）*/
#define CALD_RETURN     7u   /* 返回标定中心 */
#define CALD_PAUSE      8u   /* 换向暂停 */
#define CALD_DONE       9u
#define CALD_ERR        10u

static const float cald_ddx[CALD_DIRS] = {CALD_DIST_CM, -CALD_DIST_CM, 0.0f,         0.0f        };
static const float cald_ddy[CALD_DIRS] = {0.0f,         0.0f,          CALD_DIST_CM, -CALD_DIST_CM};
static const char * const cald_dn[CALD_DIRS] = {"+X", "-X", "+Y", "-Y"};

static struct {
  uint8  active;
  uint8  st;
  uint8  dir;
  float  lock_yaw;
  float  cx, cy;                  /* 标定中心（融合坐标）*/
  float  tx, ty;                  /* 当前运动目标 */
  float  cur_vis_x, cur_vis_y;    /* 最新视觉（仅用于显示）*/
  uint32 tick;
  uint32 prev_rx_tick;            /* 上次已处理的视觉帧时刻 */

  /* 静态测量 */
  uint8  stat_n;
  uint32 stat_last_rx;
  uint32 stat_itv_sum;
  uint32 stat_itv_min, stat_itv_max;
  float  stat_px_min, stat_px_max;
  float  stat_py_min, stat_py_max;
  uint32 stat_interval_ms;
  uint32 stat_jitter_ms;
  float  stat_noise_cm;

  /* 动态测量 */
  float  base_raw_x, base_raw_y;
  float  base_vis_x, base_vis_y;
  uint32 enc_start_t, vis_start_t;
  uint32 enc_stop_t;
  float  vis_last_x, vis_last_y;
  uint32 vis_stable_since;
  uint8  enc_started, vis_started;
  uint32 start_ms[CALD_DIRS];
  uint32 stop_ms[CALD_DIRS];

  /* Raw vision vs raw odom delay measurement */
  uint8  hist_inited;
  uint8  hist_count;
  uint8  hist_idx;
  uint32 hist_last_tick;
  uint32 hist_tick[CALD_ODOM_HIST_N];
  float  hist_x[CALD_ODOM_HIST_N];
  float  hist_y[CALD_ODOM_HIST_N];
  uint16 lag_count[CALD_DIRS];
  uint32 lag_sum_ms[CALD_DIRS];
  uint32 lag_min_ms[CALD_DIRS];
  uint32 lag_max_ms[CALD_DIRS];
  uint32 lag_avg_ms[CALD_DIRS];
  float  err_sum_cm[CALD_DIRS];
  float  err_avg_cm[CALD_DIRS];
  uint32 last_lag_ms;
  float  last_match_err_cm;
  uint8  last_match_valid;
  uint32 rec_delay_ms;
  float  rec_err_cm;
} cald;

static uint32 cald_round_delay_ms(uint32 delay_ms) {
  return ((delay_ms + (ODOM_FUSE_TICK_MS / 2u)) / ODOM_FUSE_TICK_MS) *
         ODOM_FUSE_TICK_MS;
}

static uint32 cald_clamp_round_delay_ms(uint32 delay_ms) {
  delay_ms = cald_round_delay_ms(delay_ms);
  if (delay_ms < ODOM_FUSE_TICK_MS) delay_ms = ODOM_FUSE_TICK_MS;
  if (delay_ms > ODOM_FUSE_DELAY_MAX_MS) delay_ms = ODOM_FUSE_DELAY_MAX_MS;
  return delay_ms;
}

static void cald_push_odom(uint32 tick, float x, float y) {
  cald.hist_tick[cald.hist_idx] = tick;
  cald.hist_x[cald.hist_idx] = x;
  cald.hist_y[cald.hist_idx] = y;
  cald.hist_idx = (uint8)((cald.hist_idx + 1u) % CALD_ODOM_HIST_N);
  if (cald.hist_count < CALD_ODOM_HIST_N) {
    cald.hist_count++;
  }
}

static void cald_record_odom(uint32 now) {
  if (!cald.hist_inited) {
    cald.hist_inited = 1u;
    cald.hist_last_tick = now;
    cald_push_odom(now, odom_raw_x_cm, odom_raw_y_cm);
    return;
  }

  while ((uint32)(now - cald.hist_last_tick) >= 1u) {
    cald.hist_last_tick++;
    cald_push_odom(cald.hist_last_tick, odom_raw_x_cm, odom_raw_y_cm);
  }
}

static void cald_reset_odom_history(uint32 now) {
  cald.hist_inited = 0u;
  cald.hist_count = 0u;
  cald.hist_idx = 0u;
  cald_record_odom(now);
}

static uint8 cald_match_odom(float vis_x, float vis_y, uint32 vis_rx_tick,
                             uint32 *lag_ms, float *err_cm) {
  uint8 i;
  uint8 found = 0u;
  float best_d2 = 99999999.0f;
  uint32 best_age = 0u;

  for (i = 0u; i < cald.hist_count; i++) {
    uint8 idx = (uint8)((cald.hist_idx + CALD_ODOM_HIST_N - 1u - i) %
                        CALD_ODOM_HIST_N);
    uint32 t = cald.hist_tick[idx];
    if (vis_rx_tick < t) {
      continue;
    }
    uint32 age = vis_rx_tick - t;
    if (age >= CALD_ODOM_HIST_N) {
      continue;
    }

    float dx = vis_x - cald.hist_x[idx];
    float dy = vis_y - cald.hist_y[idx];
    float d2 = dx * dx + dy * dy;
    if (!found || d2 < best_d2) {
      found = 1u;
      best_d2 = d2;
      best_age = age;
    }
  }

  if (!found) {
    return 0u;
  }
  *lag_ms = best_age * ODOM_FUSE_TICK_MS;
  *err_cm = sqrtf(best_d2);
  return 1u;
}

static void cald_add_lag_sample(uint8 dir, uint32 lag_ms, float err_cm) {
  if (dir >= CALD_DIRS) return;

  if (cald.lag_count[dir] == 0u) {
    cald.lag_min_ms[dir] = lag_ms;
    cald.lag_max_ms[dir] = lag_ms;
  } else {
    if (lag_ms < cald.lag_min_ms[dir]) cald.lag_min_ms[dir] = lag_ms;
    if (lag_ms > cald.lag_max_ms[dir]) cald.lag_max_ms[dir] = lag_ms;
  }

  cald.lag_count[dir]++;
  cald.lag_sum_ms[dir] += lag_ms;
  cald.err_sum_cm[dir] += err_cm;
  cald.lag_avg_ms[dir] = cald_round_delay_ms(
      (cald.lag_sum_ms[dir] + (uint32)(cald.lag_count[dir] / 2u)) /
      (uint32)cald.lag_count[dir]);
  cald.err_avg_cm[dir] = cald.err_sum_cm[dir] / (float)cald.lag_count[dir];
  cald.last_lag_ms = lag_ms;
  cald.last_match_err_cm = err_cm;
  cald.last_match_valid = 1u;
}

static void cald_update_recommend(void) {
  uint8 i;
  uint32 lag_sum = 0u;
  uint32 valid_n = 0u;
  float err_sum = 0.0f;

  for (i = 0u; i < CALD_DIRS; i++) {
    if (cald.lag_count[i] > 0u) {
      lag_sum += cald.lag_avg_ms[i];
      err_sum += cald.err_avg_cm[i];
      valid_n++;
    }
  }

  if (valid_n > 0u) {
    cald.rec_delay_ms = cald_clamp_round_delay_ms(
        (lag_sum + (valid_n / 2u)) / valid_n);
    cald.rec_err_cm = err_sum / (float)valid_n;
  }
}

static void cald_init(float lock_yaw) {
  uint8 i;
  memset(&cald, 0, sizeof(cald));
  cald.active   = 1u;
  cald.st       = CALD_GOTO;
  cald.lock_yaw = lock_yaw;
  cald.cx = tm_col_to_x(tm_gx_to_col(MODE2_GOTO_GRID_X));
  cald.cy = tm_row_to_y(tm_gy_to_row(MODE2_GOTO_GRID_Y));
  cald.stat_itv_min = 0xFFFFFFFFu;
  cald.stat_px_min  = 9999.0f;  cald.stat_px_max = -9999.0f;
  cald.stat_py_min  = 9999.0f;  cald.stat_py_max = -9999.0f;
  cald.rec_delay_ms = ODOM_FUSE_DELAY_MS_DEFAULT;
  for (i = 0u; i < CALD_DIRS; i++) {
    cald.start_ms[i] = 9999u;
    cald.stop_ms[i]  = 9999u;
    cald.lag_min_ms[i] = 9999u;
    cald.lag_max_ms[i] = 0u;
  }
  MotionControl_SetStartPose(0u);
  MotionControl_SetGotoCruiseSpeed(CALD_SPEED_CM_S);
  MotionControl_GotoReset(lock_yaw);
}

static void cald_step(float vis_x, float vis_y, uint8 vis_valid,
                      uint32 now, uint32 vis_rx_tick) {
  if (!cald.active || cald.st == CALD_DONE || cald.st == CALD_ERR) return;
  cald_record_odom(now);
  cald.cur_vis_x = vis_x;
  cald.cur_vis_y = vis_y;

  /* 检测新帧到达 */
  uint8 new_frame = (vis_valid && vis_rx_tick != cald.prev_rx_tick) ? 1u : 0u;
  if (new_frame) cald.prev_rx_tick = vis_rx_tick;

  switch (cald.st) {

  /* ---------- 导航到标定点 ---------- */
  case CALD_GOTO:
    if (MotionControl_GotoStep(cald.cx, cald.cy)) {
      MotionControl_Stop();
      SokobanUart_RequestMap();
      cald.tick = now;
      cald.st   = CALD_STAT_WAIT;
    }
    break;

  /* ---------- 等首帧视觉 ---------- */
  case CALD_STAT_WAIT:
    if (new_frame) {
      cald.stat_last_rx = vis_rx_tick;
      cald.stat_n       = 0u;
      cald.tick         = now;
      cald.st           = CALD_STAT_COL;
    } else if ((uint32)(now - cald.tick) > CALD_VIS_TIMEOUT) {
      cald.st = CALD_ERR;
    }
    break;

  /* ---------- 静态采集：帧率/抖动/位置噪声 ---------- */
  case CALD_STAT_COL:
    if (new_frame) {
      uint32 itv = vis_rx_tick - cald.stat_last_rx;
      cald.stat_last_rx = vis_rx_tick;
      cald.tick = now;
      cald.stat_itv_sum += itv;
      if (itv < cald.stat_itv_min) cald.stat_itv_min = itv;
      if (itv > cald.stat_itv_max) cald.stat_itv_max = itv;
      if (vis_x < cald.stat_px_min) cald.stat_px_min = vis_x;
      if (vis_x > cald.stat_px_max) cald.stat_px_max = vis_x;
      if (vis_y < cald.stat_py_min) cald.stat_py_min = vis_y;
      if (vis_y > cald.stat_py_max) cald.stat_py_max = vis_y;
      cald.stat_n++;

      if (cald.stat_n >= CALD_STAT_N) {
        float rx = cald.stat_px_max - cald.stat_px_min;
        float ry = cald.stat_py_max - cald.stat_py_min;
        cald.stat_interval_ms = cald.stat_itv_sum * 10u / cald.stat_n;
        cald.stat_jitter_ms   = (cald.stat_itv_max - cald.stat_itv_min) * 10u;
        cald.stat_noise_cm    = (rx > ry) ? rx : ry;
        cald.cx  = odom_x_cm;
        cald.cy  = odom_y_cm;
        cald.tick = now;
        cald.st  = CALD_SETTLE;
      }
    } else if ((uint32)(now - cald.tick) > CALD_VIS_TIMEOUT) {
      cald.st = CALD_ERR;
    }
    break;

  /* ---------- 静置500ms，记录动态基线 ---------- */
  case CALD_SETTLE:
    if ((uint32)(now - cald.tick) >= CALD_SETTLE_T) {
      cald.base_raw_x = odom_raw_x_cm;
      cald.base_raw_y = odom_raw_y_cm;
      cald.base_vis_x = vis_x;
      cald.base_vis_y = vis_y;
      cald_reset_odom_history(now);
      cald.st = CALD_GO;
    }
    break;

  /* ---------- 启动运动 ---------- */
  case CALD_GO:
    cald.tx = cald.cx + cald_ddx[cald.dir];
    cald.ty = cald.cy + cald_ddy[cald.dir];
    MotionControl_GotoReset(cald.lock_yaw);
    cald.enc_started = 0u;
    cald.vis_started = 0u;
    cald.tick = now;
    cald.st   = CALD_RUNNING;
    break;

  /* ---------- 动态：检测启动延迟 ---------- */
  case CALD_RUNNING: {
    uint8 arrived = MotionControl_GotoStep(cald.tx, cald.ty);
    if (!cald.enc_started) {
      float dx = odom_raw_x_cm - cald.base_raw_x;
      float dy = odom_raw_y_cm - cald.base_raw_y;
      if (dx*dx + dy*dy > CALD_THRESH_CM * CALD_THRESH_CM) {
        cald.enc_started = 1u;
        cald.enc_start_t = now;
      }
    }
    if (!cald.vis_started && new_frame) {
      float dx = vis_x - cald.base_vis_x;
      float dy = vis_y - cald.base_vis_y;
      if (dx*dx + dy*dy > CALD_THRESH_CM * CALD_THRESH_CM) {
        cald.vis_started = 1u;
        cald.vis_start_t = now;
      }
    }
    if (cald.enc_started && new_frame) {
      uint32 lag_ms = 0u;
      float err_cm = 0.0f;
      if (cald_match_odom(vis_x, vis_y, vis_rx_tick, &lag_ms, &err_cm)) {
        cald_add_lag_sample(cald.dir, lag_ms, err_cm);
      }
    }
    if (arrived || (uint32)(now - cald.tick) > CALD_DYN_TIMEOUT * 2u) {
      MotionControl_Stop();
      cald.enc_stop_t = now;
      if (cald.enc_started && cald.vis_started &&
          cald.vis_start_t >= cald.enc_start_t)
        cald.start_ms[cald.dir] =
            (uint32)(cald.vis_start_t - cald.enc_start_t) * 10u;
      cald.vis_last_x       = vis_x;
      cald.vis_last_y       = vis_y;
      cald.vis_stable_since = now;
      cald_update_recommend();
      cald.st = CALD_VIS_STOP;
    }
    break;
  }

  /* ---------- 动态：检测停止延迟（视觉判稳）---------- */
  case CALD_VIS_STOP:
    if (new_frame) {
      float dx = vis_x - cald.vis_last_x;
      float dy = vis_y - cald.vis_last_y;
      if (dx*dx + dy*dy > 0.3f * 0.3f) {
        cald.vis_last_x       = vis_x;
        cald.vis_last_y       = vis_y;
        cald.vis_stable_since = now;
      }
    }
    if ((uint32)(now - cald.vis_stable_since) >= CALD_STABLE_T) {
      if (cald.vis_stable_since >= cald.enc_stop_t)
        cald.stop_ms[cald.dir] =
            (uint32)(cald.vis_stable_since - cald.enc_stop_t) * 10u;
      else
        cald.stop_ms[cald.dir] = 0u;
      MotionControl_GotoReset(cald.lock_yaw);
      cald.st = CALD_RETURN;
    } else if ((uint32)(now - cald.enc_stop_t) > CALD_DYN_TIMEOUT) {
      MotionControl_GotoReset(cald.lock_yaw);
      cald.st = CALD_RETURN;       /* 超时保持9999，进入返回 */
    }
    break;

  /* ---------- 返回标定中心 ---------- */
  case CALD_RETURN:
    if (MotionControl_GotoStep(cald.cx, cald.cy)) {
      MotionControl_Stop();
      cald.tick = now;
      cald.st   = CALD_PAUSE;
    }
    break;

  /* ---------- 换向暂停300ms ---------- */
  case CALD_PAUSE:
    if ((uint32)(now - cald.tick) >= CALD_PAUSE_T) {
      cald.dir++;
      if (cald.dir >= CALD_DIRS) {
        cald_update_recommend();
        cald.st = CALD_DONE;
      } else {
        cald.tick = now;
        cald.st   = CALD_SETTLE;
      }
    }
    break;
  }
}

static void cald_display(void) {
  uint8 i;
  ips200_set_font(IPS200_8X16_FONT);

  /* 标题 + 状态 */
  ips200_show_string(0, 0, "FUSE DELAY CALIB");
  ips200_show_string(0, 16, "ST:");
  ips200_show_uint(24, 16, cald.st, 2);
  ips200_show_string(56, 16, "DIR:");
  ips200_show_string(88, 16, (cald.dir < CALD_DIRS) ? cald_dn[cald.dir] : "--");

  /* 静态结果（采集完成后显示）*/
  if (cald.stat_interval_ms > 0u) {
    ips200_show_string(0, 32, "FPS:");
    ips200_show_uint(32, 32, 1000u / cald.stat_interval_ms, 3);
    ips200_show_string(72, 32, "JIT:");
    ips200_show_uint(104, 32, cald.stat_jitter_ms, 3);
    ips200_show_string(144, 32, "ms");
    ips200_show_string(0, 48, "NOISE:");
    ips200_show_float(48, 48, cald.stat_noise_cm, 4, 1);
    ips200_show_string(88, 48, "cm");
  } else {
    ips200_show_string(0, 32, "STAT:collecting ");
    ips200_show_uint(128, 32, cald.stat_n, 2);
    ips200_show_string(0, 48, "                ");
  }

  /* 动态结果（逐行，测到了就显示）*/
  for (i = 0u; i < CALD_DIRS; i++) {
    uint16 y = (uint16)(68u + (uint16)i * 16u);
    ips200_show_string(0, y, cald_dn[i]);
    ips200_show_string(24, y, " L:");
    if (cald.lag_count[i] > 0u)
      ips200_show_uint(48, y, cald.lag_avg_ms[i], 4);
    else
      ips200_show_string(48, y, "----");
    ips200_show_string(96, y, "E:");
    if (cald.lag_count[i] > 0u)
      ips200_show_float(112, y, cald.err_avg_cm[i], 4, 1);
    else
      ips200_show_string(112, y, "----");
  }

  /* 完成后：均值与建议值 */
  if (cald.st == CALD_DONE) {
    ips200_show_string(0, 140, "LAG AVG:");
    ips200_show_uint(64, 140, cald.rec_delay_ms, 4);
    ips200_show_string(112, 140, "ERR:");
    ips200_show_float(144, 140, cald.rec_err_cm, 4, 1);
    ips200_show_string(0, 156, "RECOMMEND:");
    ips200_show_uint(80, 156, cald.rec_delay_ms, 4);
    ips200_show_string(128, 156, "ms");
  } else if (cald.st == CALD_ERR) {
    ips200_show_string(0, 140, "ERR: NO VISION  ");
  }

  /* 实时数据（小字）*/
  ips200_set_font(IPS200_6X8_FONT);
  ips200_show_string(0, 200, "RAW:");
  ips200_show_float(24, 200, odom_raw_x_cm, 5, 1);
  ips200_show_string(60, 200, ",");
  ips200_show_float(66, 200, odom_raw_y_cm, 5, 1);
  ips200_show_string(0, 210, "VIS:");
  ips200_show_float(24, 210, cald.cur_vis_x, 5, 1);
  ips200_show_string(60, 210, ",");
  ips200_show_float(66, 210, cald.cur_vis_y, 5, 1);
  ips200_show_string(0, 220, "LAG:");
  if (cald.last_match_valid)
    ips200_show_uint(24, 220, cald.last_lag_ms, 4);
  else
    ips200_show_string(24, 220, "----");
  ips200_show_string(60, 220, "ERR:");
  if (cald.last_match_valid)
    ips200_show_float(84, 220, cald.last_match_err_cm, 4, 1);
  else
    ips200_show_string(84, 220, "----");
  ips200_set_font(IPS200_8X16_FONT);
}

int main(void) {
  static float run_lock_yaw_deg = 0.0f;
  static int last_special_mode = -1;
  static uint32 odom_win_last_tick = 0u;
  static uint8 odom_win_inited = 0u;
  static uint8 odom_win_idx = 0u;
  static float odom_win_last_x_cm = 0.0f;
  static float odom_win_last_y_cm = 0.0f;
  static uint16 odom_fuse_delay_ms = ODOM_FUSE_DELAY_MS_DEFAULT;
  static uint8 odom_fuse_delay_ticks = 0u;
  static float odom_win_dx[ODOM_FUSE_DELAY_MAX_TICKS];
  static float odom_win_dy[ODOM_FUSE_DELAY_MAX_TICKS];
  static float odom_win_sum_dx = 0.0f;
  static float odom_win_sum_dy = 0.0f;
  static float odom_delta_120_x_cm = 0.0f;
  static float odom_delta_120_y_cm = 0.0f;
  static float vision_p120_x_cm = 0.0f;
  static float vision_p120_y_cm = 0.0f;
  static uint8 vision_p120_valid = 0u;
  static float raw_vis_x_cm = 0.0f;
  static float raw_vis_y_cm = 0.0f;
  static uint32 raw_vis_rx_tick = 0u;
  static uint8 raw_vis_valid = 0u;
  static float vis_filt_x_cm = 0.0f;
  static float vis_filt_y_cm = 0.0f;
  static uint32 vis_filt_last_rx_tick = 0u;
  static uint32 vis_filt_eff_tick = 0u;
  static uint8 vis_filt_inited = 0u;
  static float fused_pose_x_cm = 0.0f;
  static float fused_pose_y_cm = 0.0f;
  static uint8_t prev_wall_x = 0u, prev_wall_y = 0u;
  static float wall_anchor_x = 0.0f, wall_anchor_y = 0.0f;
  static float wall_raw_entry_x = 0.0f, wall_raw_entry_y = 0.0f;

  clock_init(SYSTEM_CLOCK_600M); // 不可删除
  debug_init();                  // 调试端口初始???

  if (odom_fuse_delay_ms > ODOM_FUSE_DELAY_MAX_MS) {
    odom_fuse_delay_ms = ODOM_FUSE_DELAY_MAX_MS;
  }

  if (odom_fuse_delay_ms < ODOM_FUSE_TICK_MS) {
    odom_fuse_delay_ms = ODOM_FUSE_TICK_MS;
  }

  odom_fuse_delay_ticks =
      (uint8)((odom_fuse_delay_ms + (ODOM_FUSE_TICK_MS - 1u)) /
              ODOM_FUSE_TICK_MS);

  if (odom_fuse_delay_ticks == 0u) {
    odom_fuse_delay_ticks = 1u;
  }

  if (odom_fuse_delay_ticks > ODOM_FUSE_DELAY_MAX_TICKS) {
    odom_fuse_delay_ticks = ODOM_FUSE_DELAY_MAX_TICKS;
  }

  // 此处编写用户代码 例如外设初始化代码等
  Init();
  // 此处编写用户代码 例如外设初始化代码等
  while (1) {
    button_handler(); // 处理按键输入
    uint32 now_tick_10ms = pit_ch2_10ms_tick;
    uint32 last_track_rx_tick_10ms = SokobanUart_GetLastTrackRxTick10ms();
    uint32 track_age_ms = 0xFFFFFFFFu;

    if (sokoban_track_received && last_track_rx_tick_10ms > 0u &&
        now_tick_10ms >= last_track_rx_tick_10ms) {
      track_age_ms = (now_tick_10ms - last_track_rx_tick_10ms) * 10u;
    }

    {
      uint32 now_tick = now_tick_10ms;
      if (!odom_win_inited) {
        uint8 i = 0u;
        odom_win_inited = 1u;
        odom_win_last_tick = now_tick;
        odom_win_last_x_cm = odom_raw_x_cm;
        odom_win_last_y_cm = odom_raw_y_cm;
        odom_win_idx = 0u;
        odom_win_sum_dx = 0.0f;
        odom_win_sum_dy = 0.0f;
        for (i = 0u; i < ODOM_FUSE_DELAY_MAX_TICKS; i++) {
          odom_win_dx[i] = 0.0f;
          odom_win_dy[i] = 0.0f;
        }
      } else {
        while ((uint32)(now_tick - odom_win_last_tick) >= 1u) {
          odom_win_last_tick++;
          odom_win_idx = (uint8)((odom_win_idx + 1u) % odom_fuse_delay_ticks);
          odom_win_sum_dx -= odom_win_dx[odom_win_idx];
          odom_win_sum_dy -= odom_win_dy[odom_win_idx];
          odom_win_dx[odom_win_idx] = 0.0f;
          odom_win_dy[odom_win_idx] = 0.0f;
        }

        {
          float dx = odom_raw_x_cm - odom_win_last_x_cm;
          float dy = odom_raw_y_cm - odom_win_last_y_cm;
          odom_win_last_x_cm = odom_raw_x_cm;
          odom_win_last_y_cm = odom_raw_y_cm;

          odom_win_dx[odom_win_idx] += dx;
          odom_win_dy[odom_win_idx] += dy;
          odom_win_sum_dx += dx;
          odom_win_sum_dy += dy;
        }
      }

      odom_delta_120_x_cm = odom_win_sum_dx;
      odom_delta_120_y_cm = odom_win_sum_dy;
    }

    // Vision correction + EMA smoothing filter
    if ((2 == special_mode) || (3 == special_mode)) {
      if (sokoban_track_dirty) {
        float vision_x_cm = 0.0f;
        float vision_y_cm = 0.0f;

        if (0 == SokobanUart_GetPlayerFieldCm(&vision_x_cm, &vision_y_cm) &&
            vision_x_cm >= 0.0f && vision_x_cm <= FIELD_W_CM &&
            vision_y_cm >= 0.0f && vision_y_cm <= FIELD_H_CM) {
          uint32 rx_tick = SokobanUart_GetLastTrackRxTick10ms();
          raw_vis_x_cm = vision_x_cm;
          raw_vis_y_cm = vision_y_cm;
          raw_vis_rx_tick = rx_tick;
          raw_vis_valid = 1u;
          if (!vis_filt_inited) {
            vis_filt_x_cm = vision_x_cm;
            vis_filt_y_cm = vision_y_cm;
            vis_filt_last_rx_tick = rx_tick;
            vis_filt_eff_tick = rx_tick;
            vis_filt_inited = 1u;
          } else {
            /* alpha 用真实帧间隔，不受等效时间戳漂移影响 */
            float dt_ms = (float)(rx_tick - vis_filt_last_rx_tick) * 10.0f;
            if (dt_ms < 1.0f) dt_ms = 1.0f;
            float alpha = dt_ms / (dt_ms + VIS_FILT_TAU_MS);
            vis_filt_x_cm += alpha * (vision_x_cm - vis_filt_x_cm);
            vis_filt_y_cm += alpha * (vision_y_cm - vis_filt_y_cm);
            vis_filt_last_rx_tick = rx_tick;
            /* 等效时间戳：加权推进，用于下游 track_age 感知滤波延迟 */
            uint32 tick_gap = rx_tick - vis_filt_eff_tick;
            uint32 tick_adv = (uint32)(alpha * (float)tick_gap + 0.5f);
            if (tick_adv == 0u && tick_gap > 0u) tick_adv = 1u;
            vis_filt_eff_tick += tick_adv;
            if (vis_filt_eff_tick > rx_tick) vis_filt_eff_tick = rx_tick;
          }
          vision_p120_x_cm = vis_filt_x_cm;
          vision_p120_y_cm = vis_filt_y_cm;
          vision_p120_valid = 1u;
        }
        sokoban_track_dirty = 0u;
      }
      if (vis_filt_inited && now_tick_10ms >= vis_filt_eff_tick) {
        track_age_ms = (now_tick_10ms - vis_filt_eff_tick) * 10u;
      }
    }

    if ((2 == special_mode || 3 == special_mode) && !cald.active &&
        vision_p120_valid &&
        track_age_ms <= VISION_STALE_MAX_MS) {
      float vision_weight = 1.0f;
      float pred_x_cm = vision_p120_x_cm + odom_delta_120_x_cm;
      float pred_y_cm = vision_p120_y_cm + odom_delta_120_y_cm;

      if (track_age_ms > VISION_FRESH_MAX_MS) {
        vision_weight =
            (float)(VISION_STALE_MAX_MS - track_age_ms) /
            (float)(VISION_STALE_MAX_MS - VISION_FRESH_MAX_MS);
        if (vision_weight < 0.0f) {
          vision_weight = 0.0f;
        }
      }

      /* 贴墙轴：视觉被游戏逻辑钳位，该轴完全由编码器驱动 */
      uint8_t wall_x = 0u, wall_y = 0u;
      TM_GetWallAdjFlags(odom_x_cm, odom_y_cm, &wall_x, &wall_y);

      /* 进入通道/直角时锚定最后一次视觉融合位置，
       * 离开时不重置（下一帧视觉重新介入会平滑覆盖） */
      if (wall_x && !prev_wall_x) {
        wall_anchor_x    = fused_pose_x_cm;
        wall_raw_entry_x = odom_raw_x_cm;
      }
      if (wall_y && !prev_wall_y) {
        wall_anchor_y    = fused_pose_y_cm;
        wall_raw_entry_y = odom_raw_y_cm;
      }
      prev_wall_x = wall_x;
      prev_wall_y = wall_y;

      /* 贴墙轴：锚点 + 原始编码器增量，不使用冻结的 external pose */
      float wx = wall_x ? 0.0f : vision_weight;
      float wy = wall_y ? 0.0f : vision_weight;
      fused_pose_x_cm = wall_x
          ? (wall_anchor_x + (odom_raw_x_cm - wall_raw_entry_x))
          : (odom_x_cm * (1.0f - wx) + pred_x_cm * wx);
      fused_pose_y_cm = wall_y
          ? (wall_anchor_y + (odom_raw_y_cm - wall_raw_entry_y))
          : (odom_y_cm * (1.0f - wy) + pred_y_cm * wy);
      MotionControl_SetExternalPoseCm(fused_pose_x_cm, fused_pose_y_cm);
      MotionControl_UseExternalPose(1u);
      /* 贴墙通道内降低 GotoStep 巡航速度，避免编码器无修正时冲过头 */
      if (wall_x || wall_y) {
        MotionControl_SetGotoCruiseSpeed(VIS_WALL_GOTO_SPEED);
      } else {
        MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
      }
    } else {
      MotionControl_UseExternalPose(0u);
      fused_pose_x_cm = odom_x_cm;
      fused_pose_y_cm = odom_y_cm;
    }

    if (last_special_mode != special_mode) {
      ips200_clear();

      if (2 == special_mode) {
        run_lock_yaw_deg = eulerAngle_yaw;
        vis_filt_inited = 0u;
        if (gpio_get_level(C5) == 0) {
          /* C5=LOW → 融合延迟标定模式 */
          cald_init(run_lock_yaw_deg);
          raw_vis_valid = 0u;
          raw_vis_rx_tick = 0u;
        } else {
          cald.active = 0u;
#if USE_MANUAL_MAP
          /* 手动地图模式：直接解析硬编码地图，跳过 UART 等待 */
          TM_StartWithTestMap(run_lock_yaw_deg, g_test_map);
#else
          /* 正常模式：先跑到接收点，再等上位机发地图 */
          TM_Start(run_lock_yaw_deg, MODE2_GOTO_GRID_X, MODE2_GOTO_GRID_Y);
#endif
        }
      } else if (0 == special_mode) {
        display_menu();
      }

      last_special_mode = special_mode;
    }

    if (0 == special_mode) {
      // 菜单模式：保持菜单动画与交互刷新
      update_menu_animation();
      continue;
    }

    if (1 == special_mode) {
      // 定位显示模式：仅显示全局定位相关信息
      ips200_show_string(0, 0, "MODE:LOC");
      ips200_show_string(0, 16, "X:");
      ips200_show_float(24, 16, odom_x_cm, 6, 2);

      ips200_show_string(0, 32, "Y:");
      ips200_show_float(24, 32, odom_y_cm, 6, 2);

      ips200_show_string(0, 48, "Yaw:");
      ips200_show_float(40, 48, eulerAngle_yaw, 6, 2);

      ips200_show_string(0, 64, "Vx:");
      ips200_show_float(32, 64, odom_vx, 6, 2);

      ips200_show_string(0, 80, "Vy:");
      ips200_show_float(32, 80, odom_vy, 6, 2);
      continue;
    }

    if (2 == special_mode) {
      if (cald.active) {
        cald_step(raw_vis_x_cm, raw_vis_y_cm,
                  raw_vis_valid, now_tick_10ms, raw_vis_rx_tick);
        cald_display();
        continue;
      }
      float raw_player_x_cm = -1.0f;
      float raw_player_y_cm = -1.0f;
      int8_t raw_player_ret =
          SokobanUart_GetPlayerFieldCm(&raw_player_x_cm, &raw_player_y_cm);
      uint32 display_track_age_ms =
          (track_age_ms == 0xFFFFFFFFu) ? 9999u : track_age_ms;
      if (display_track_age_ms > 9999u) {
        display_track_age_ms = 9999u;
      }
      TM_Step();
      TM_DrawDisplay();
      ips200_set_font(IPS200_6X8_FONT);

      /* 实时显示视觉玩家位置???20ms积分以及融合后的全局相对位置 */
      ips200_show_string(0, 180, "VIS:");
      ips200_show_float(24, 180, vision_p120_x_cm, 5, 1);
      ips200_show_string(54, 180, ",");
      ips200_show_float(60, 180, vision_p120_y_cm, 5, 1);

      ips200_show_string(0, 190, "INT:");
      ips200_show_float(24, 190, odom_delta_120_x_cm, 5, 1);
      ips200_show_string(54, 190, ",");
      ips200_show_float(60, 190, odom_delta_120_y_cm, 5, 1);

      ips200_show_string(0, 200, "FUS:");
      ips200_show_float(24, 200, fused_pose_x_cm, 5, 1);
      ips200_show_string(54, 200, ",");
      ips200_show_float(60, 200, fused_pose_y_cm, 5, 1);

      ips200_show_string(0, 210, "RET:");
      ips200_show_int(24, 210, raw_player_ret, 3);
      ips200_show_string(72, 210, "AGE:");
      ips200_show_uint(96, 210, display_track_age_ms, 4);
      ips200_show_string(0, 220, "RAW:");
      ips200_show_float(24, 220, raw_player_x_cm, 5, 1);
      ips200_show_string(54, 220, ",");
      ips200_show_float(60, 220, raw_player_y_cm, 5, 1);
      ips200_set_font(IPS200_8X16_FONT);

      continue;
    }

    // 其他模式保留简单提示页
    ips200_show_string(0, 0, "MODE:");
    ips200_show_int(40, 0, special_mode, 2);
    ips200_show_string(0, 16, "No page");
    // ips200_show_int(0, 32, gpio_get_level(C5), 1);
    // ips200_show_int(0, 48, gpio_get_level(C6), 1);
    // ips200_show_int(0, 64, gpio_get_level(C2), 1);
    // ips200_show_int(0, 80, gpio_get_level(D27), 1);        
  }
}





