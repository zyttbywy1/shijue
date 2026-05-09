/*=============================================================================
 * task_manager.c
 * 任务管理器：封装任务1/2/3的完整状态机逻辑
 *
 * 外部依赖（需�?isr.h 或对应模块中声明）：
 *   uint8_t  sokoban_map_received;
 *   uint8_t  sokoban_map_complete;
 *   uint8_t  sokoban_map_has_patterns;  �?新增，由 UART 解析器赋�?
 *   uint32_t pit_ch2_10ms_tick;
 *   float    eulerAngle_yaw;
 *   void     SokobanUart_RequestMap(void);
 *   int8_t   SokobanUart_SelectBestStartPoint(...);
 *   int8_t   SokobanUart_BuildLevelFromMap(...);
 *   void     SokobanUart_DrawMapOnIps200(uint16, uint16);
 *   void     SokobanUart_DrawTrackingOnIps200(uint16, uint16);
 *   void     MotionControl_Stop/GotoReset/GotoStep/SetGotoCruiseSpeed/SetStartPose
 *============================================================================*/

#include "task_manager.h"
#include "control.h"
#include "isr.h"
#include "uart.h"

#define TM_SEG_SETTLE_TICKS 15u  /* 段间等待视觉收敛: 15*10ms = 150ms */
#define CFG_BOX_AVOID_CM    3.5f /* 绕箱侧向避让偏移量 (cm) */

/* ----------------------------------------------------------------
 * 模块级变�?
 * ---------------------------------------------------------------- */
TaskManager g_tm;
uint8_t g_tm_level[TM_MAP_SIZE];
uint8_t test_fusion_nav_flag = 0;//1是测试地图，0是正式地图

/* ----------------------------------------------------------------
 * 墙壁邻接查询（供融合层使用）
 * ---------------------------------------------------------------- */
void TM_GetWallAdjFlags(float x_cm, float y_cm,
                        uint8_t *wall_x, uint8_t *wall_y) {
  uint8_t col = tm_x_to_col(x_cm);
  uint8_t row = tm_y_to_row(y_cm);
  uint8_t wl = 0u, wr = 0u, wu = 0u, wd = 0u;

  /* X 轴：检查左右 */
  if (col == 0u ||
      g_tm_level[row * TM_MAP_W + (col - 1u)] == SOKOBAN_LD_WALL)
    wl = 1u;
  if (col >= TM_MAP_W - 1u ||
      g_tm_level[row * TM_MAP_W + (col + 1u)] == SOKOBAN_LD_WALL)
    wr = 1u;

  /* Y 轴：检查上下（row-1 = +Y 方向，row+1 = -Y 方向）*/
  if (row == 0u ||
      g_tm_level[(row - 1u) * TM_MAP_W + col] == SOKOBAN_LD_WALL)
    wu = 1u;
  if (row >= TM_MAP_H - 1u ||
      g_tm_level[(row + 1u) * TM_MAP_W + col] == SOKOBAN_LD_WALL)
    wd = 1u;

  /* 仅两侧都有墙（通道）才判定该轴被游戏逻辑钳位 */
  *wall_x = (wl && wr) ? 1u : 0u;
  *wall_y = (wu && wd) ? 1u : 0u;

  /* 直角检测：周边八个方块中任意一组 L 形三格（两正交 + 对角）全为墙
   * 说明机器人贴着内角，游戏可能在两轴同时钳位，两轴均切换为编码器 */
  uint8_t wlu = ((col == 0u || row == 0u) ||
      g_tm_level[(row-1u)*TM_MAP_W + (col-1u)] == SOKOBAN_LD_WALL) ? 1u : 0u;
  uint8_t wru = ((col >= TM_MAP_W-1u || row == 0u) ||
      g_tm_level[(row-1u)*TM_MAP_W + (col+1u)] == SOKOBAN_LD_WALL) ? 1u : 0u;
  uint8_t wld = ((col == 0u || row >= TM_MAP_H-1u) ||
      g_tm_level[(row+1u)*TM_MAP_W + (col-1u)] == SOKOBAN_LD_WALL) ? 1u : 0u;
  uint8_t wrd = ((col >= TM_MAP_W-1u || row >= TM_MAP_H-1u) ||
      g_tm_level[(row+1u)*TM_MAP_W + (col+1u)] == SOKOBAN_LD_WALL) ? 1u : 0u;

  if ((wl && wu && wlu) || (wr && wu && wru) ||
      (wl && wd && wld) || (wr && wd && wrd)) {
    *wall_x = 1u;
    *wall_y = 1u;
  }
}

/* 8方向增量（与 sokoban_solver 一致）*/
static const int8_t s_dr8[8] = {-1, -1, 0, 1, 1, 1, 0, -1};
static const int8_t s_dc8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

/* 4方向：N E S W */
static const int8_t s_dr4[4] = {-1, 0, 1, 0};
static const int8_t s_dc4[4] = {0, 1, 0, -1};
/* 站在目标 N/E/S/W 侧时，面向目标的方向编码 */
static const uint8_t s_face4[4] = {4u, 6u, 0u, 2u};

/* 该变量已弃用于任务判定，改为自动检测目标点布局�?
 * 保留仅供显示/调试用途�?*/
uint8_t sokoban_map_has_patterns = 0u;

/* ================================================================
 * 内部辅助：目标点布局检测（区分任务1与任�?�?
 * ================================================================
 * 任务1：目标点全在同一行或同一列（"连成一�?�?
 * 任务2：目标点分散在不同行�?
 * 任务3：有炸弹（优先级最高）
 * ================================================================ */
static uint8_t tm_targets_are_collinear(void) {
  uint8_t nt = sokoban_get_nt();
  uint8_t i;
  uint8_t r0, c0;
  uint8_t same_row = 1u;
  uint8_t same_col = 1u;

  if (nt <= 1u)
    return 1u; /* 0�?个目标视为共�?*/

  r0 = (uint8_t)(sokoban_get_tgt_pos(0u) / TM_MAP_W);
  c0 = (uint8_t)(sokoban_get_tgt_pos(0u) % TM_MAP_W);

  for (i = 1u; i < nt; i++) {
    uint8_t ri = (uint8_t)(sokoban_get_tgt_pos(i) / TM_MAP_W);
    uint8_t ci = (uint8_t)(sokoban_get_tgt_pos(i) % TM_MAP_W);
    if (ri != r0)
      same_row = 0u;
    if (ci != c0)
      same_col = 0u;
  }

  return (same_row || same_col) ? 1u : 0u;
}

/* ================================================================
 * 内部辅助：face_dir → 世界 yaw 角度
 * face_dir: 0=N(Y+) 2=E(X+) 4=S(Y-) 6=W(X-)
 * ================================================================ */
static float tm_face_dir_to_yaw(uint8_t face_dir, float lock_yaw) {
  float offset = 0.0f;
  switch (face_dir) {
  case 0u: offset = 0.0f;   break; /* N → Y+ */
  case 2u: offset = -90.0f; break; /* E → X+ */
  case 4u: offset = 180.0f; break; /* S → Y- */
  case 6u: offset = 90.0f;  break; /* W → X- */
  default: break;
  }
  float yaw = lock_yaw + offset;
  while (yaw > 180.0f)  yaw -= 360.0f;
  while (yaw < -180.0f) yaw += 360.0f;
  return yaw;
}

/* ================================================================
 * 内部辅助：扫描站立格寻找
 * ================================================================ */

// 为求解器格位 target_pos 在4方向中找一个有效站立格。
// is_box=1 时额外排除其他箱子占据的格。
// 返回站立格的求解器格位，0xFF=找不到。
// face_dir：从站立格面向目标的方向（0=N 2=E 4=S 6=W）。
static uint8_t tm_find_stand_pos(uint8_t target_pos, uint8_t is_box,
                                 uint8_t *face_dir) {
  uint8_t row = (uint8_t)(target_pos / TM_MAP_W);
  uint8_t col = (uint8_t)(target_pos % TM_MAP_W);
  uint8_t nb = sokoban_get_nb();
  uint8_t nt = sokoban_get_nt();
  uint8_t player_pos = sokoban_get_player_pos();

  uint8_t best_sp = 0xFFu;
  uint8_t best_fd = 0u;
  uint16_t best_dist = 0xFFFFu;

  for (uint8_t d = 0u; d < 4u; d++) {
    int8_t sr = (int8_t)row + s_dr4[d];
    int8_t sc = (int8_t)col + s_dc4[d];

    // 边界检查（游戏区域 r:[1,10] c:[1,14]）
    if (sr < 1 || sr >= (int8_t)(TM_MAP_H - 1) || sc < 1 ||
        sc >= (int8_t)(TM_MAP_W - 1))
      continue;

    uint8_t sp = (uint8_t)((uint8_t)sr * TM_MAP_W + (uint8_t)sc);
    if (sokoban_map_is_wall(sp))
      continue;

    // 不允许站在其他目标点上识别（两个目标挨着的情况）
    {
      uint8_t on_target = 0u;
      for (uint8_t ti = 0u; ti < nt; ti++) {
        if (sokoban_get_tgt_pos(ti) == sp) {
          on_target = 1u;
          break;
        }
      }
      if (on_target)
        continue;
    }

    // 检查是否被其他箱子占据
    if (is_box) {
      uint8_t blocked = 0u;
      for (uint8_t bi = 0u; bi < nb; bi++) {
        uint8_t bp = sokoban_get_box_pos(bi);
        if (bp != target_pos && bp == sp) {
          blocked = 1u;
          break;
        }
      }
      if (blocked)
        continue;
    }

    // 可达性校验 + 路径距离比较：选最近的有效站立格
    if (sokoban_plan_player_path(player_pos, sp) != 0)
      continue;

    uint16_t dist = sokoban_get_move_count();
    if (dist < best_dist) {
      best_dist = dist;
      best_sp = sp;
      best_fd = s_face4[d];
    }
  }

  if (best_sp == 0xFFu)
    return 0xFFu;

  if (face_dir)
    *face_dir = best_fd;
  return best_sp;
}

/* ================================================================
 * 内部辅助：最近邻贪心排序扫描列表
 * ================================================================
 * �?start_pos（玩家位置）出发，每次选距离当前位置最近的
 * 未访问站立格，O(n²) 复杂度（n �?16，瞬间完成）�?
 * 使用曼哈顿距离作为启发�?
 * ================================================================ */
static void tm_sort_scan_nearest(uint8_t start_pos) {
  uint8_t n = g_tm.scan_cnt;
  uint8_t i, j;

  if (n <= 1u)
    return;

  uint8_t cur_pos = start_pos;

  for (i = 0u; i < n - 1u; i++) {
    uint16_t best_dist = 0xFFFFu;
    uint8_t best_j = i;

    for (j = i; j < n; j++) {
      uint8_t target_pos = g_tm.scan_list[j].stand_pos;
      uint16_t dist = 0xFFFFu;

      if (sokoban_plan_player_path(cur_pos, target_pos) == 0) {
        dist = sokoban_get_move_count();
      }

      if (dist < best_dist) {
        best_dist = dist;
        best_j = j;
      }
    }

    /* �?best_j 换到位置 i */
    if (best_j != i) {
      TM_ScanObj tmp = g_tm.scan_list[i];
      g_tm.scan_list[i] = g_tm.scan_list[best_j];
      g_tm.scan_list[best_j] = tmp;
    }

    /* 更新当前位置到刚选中的站立格 */
    cur_pos = g_tm.scan_list[i].stand_pos;
  }
}

/* ================================================================
 * 内部辅助：炸弹爆炸后更新 g_tm_level（墙变空地）
 * ================================================================ */
static void tm_update_level_after_bomb(uint8_t detonate_pos) {
  uint8_t r0 = (uint8_t)(detonate_pos / TM_MAP_W);
  uint8_t c0 = (uint8_t)(detonate_pos % TM_MAP_W);
  int8_t dr, dc;

  for (dr = -1; dr <= 1; dr++) {
    for (dc = -1; dc <= 1; dc++) {
      uint8_t er = (uint8_t)((int8_t)r0 + dr);
      uint8_t ec = (uint8_t)((int8_t)c0 + dc);
      if (er > 0u && er < TM_MAP_H - 1u && ec > 0u && ec < TM_MAP_W - 1u) {
        uint8_t ep = (uint8_t)(er * TM_MAP_W + ec);
        if (g_tm_level[ep] == SOKOBAN_LD_WALL) {
          g_tm_level[ep] = SOKOBAN_LD_EMPTY;
        }
      }
    }
  }
  /* 炸弹本身也消�?*/
  if (g_tm_level[detonate_pos] == SOKOBAN_LD_BOMB) {
    g_tm_level[detonate_pos] = SOKOBAN_LD_EMPTY;
  }
}

/* ================================================================
 * 内部辅助：用融合位姿同步求解器玩家起�?
 * ================================================================ */
static uint8_t tm_try_get_fused_player_grid(uint8_t *out_row, uint8_t *out_col) {
  float px = 0.0f;
  float py = 0.0f;

  if (out_row == NULL || out_col == NULL)
    return 0u;

  if (SokobanUart_GetPlayerFieldCm(&px, &py) != 0)
    return 0u;

  if (px < 0.0f || px > TM_FIELD_W || py < 0.0f || py > TM_FIELD_H)
    return 0u;

  if (px >= TM_FIELD_W)
    px = TM_FIELD_W - 0.001f;
  if (py >= TM_FIELD_H)
    py = TM_FIELD_H - 0.001f;

  {
    uint8_t col = (uint8_t)(px / TM_CELL_W);
    uint8_t row = (uint8_t)((TM_MAP_H - 1u) - (uint8_t)(py / TM_CELL_H));
    uint8_t pos = (uint8_t)(row * TM_MAP_W + col);

    if (row >= TM_MAP_H || col >= TM_MAP_W)
      return 0u;
    if (sokoban_map_is_wall(pos))
      return 0u;

    *out_row = row;
    *out_col = col;
  }

  return 1u;
}

static void tm_sync_runtime_player_for_solve(uint8_t prefer_fused_pose) {
  uint8_t row = g_tm.player_row;
  uint8_t col = g_tm.player_col;
  uint8_t nb = sokoban_get_nb();
  uint8_t bp[8];

  if (prefer_fused_pose) {
    uint8_t fused_row = 0u;
    uint8_t fused_col = 0u;
    if (tm_try_get_fused_player_grid(&fused_row, &fused_col)) {
      row = fused_row;
      col = fused_col;
      g_tm.player_row = fused_row;
      g_tm.player_col = fused_col;
    }
  }

  if (nb > 8u)
    nb = 8u;

  for (uint8_t i = 0u; i < nb; i++) {
    bp[i] = sokoban_get_box_pos(i);
  }

  sokoban_set_runtime_state(bp, nb, (uint8_t)(row * TM_MAP_W + col));
}

/* ---- 通用辅助：以 player_row/col 为目标准备 GotoStep ---- */
static void tm_prepare_goto_player(uint8_t next_stage) {
  g_tm.player_start_x = tm_col_to_x(g_tm.player_col);
  g_tm.player_start_y = tm_row_to_y(g_tm.player_row);
  g_tm.tgt_x = g_tm.player_start_x;
  g_tm.tgt_y = g_tm.player_start_y;
  MotionControl_GotoReset(g_tm.lock_yaw);
  g_tm.sub_stage = next_stage;
}

/* ---- 通用辅助：以指定网格坐标为目标准备 GotoStep ---- */
static void tm_prepare_goto_grid(uint8_t row, uint8_t col, uint8_t next_stage) {
  g_tm.player_start_x = tm_col_to_x(col);
  g_tm.player_start_y = tm_row_to_y(row);
  g_tm.tgt_x = g_tm.player_start_x;
  g_tm.tgt_y = g_tm.player_start_y;
  MotionControl_GotoReset(g_tm.lock_yaw);
  g_tm.sub_stage = next_stage;
}

/* ================================================================
 * 内部辅助：绕箱侧向偏移计算
 * 在段起点的 3x3 邻域内查找箱子，对行进方向的侧方箱子施加远离偏移。
 * 行进方向（前/后）的箱子不偏移（推箱轴不能偏）。
 * 返回偏移量通过 out_ox / out_oy 输出（单位 cm，世界坐标系）。
 * ================================================================ */
static void tm_calc_box_avoid_offset(uint8_t start_row, uint8_t start_col,
                                     uint8_t dir,
                                     float *out_ox, float *out_oy) {
  /* 行进方向单位向量 */
  int8_t md_r = s_dr8[dir];
  int8_t md_c = s_dc8[dir];

  float ox = 0.0f;
  float oy = 0.0f;

  uint8_t nb = sokoban_get_nb();
  for (uint8_t bi = 0u; bi < nb; bi++) {
    uint8_t bpos = sokoban_get_box_pos(bi);
    if (bpos == 0xFFu) continue;

    int8_t brow = (int8_t)(bpos / TM_MAP_W);
    int8_t bcol = (int8_t)(bpos % TM_MAP_W);
    int8_t dr = brow - (int8_t)start_row;
    int8_t dc = bcol - (int8_t)start_col;

    /* 只处理 3x3 邻域内（|dr|<=1, |dc|<=1）且非自身的格子 */
    if (dr < -1 || dr > 1 || dc < -1 || dc > 1) continue;
    if (dr == 0 && dc == 0) continue;

    /* 排除前方（推箱方向）和正后方 */
    if (dr == md_r && dc == md_c) continue;   /* 正前方：推箱轴不偏 */
    if (dr == -md_r && dc == -md_c) continue; /* 正后方：不影响绕行 */

    /* X 分量：dc != 0 → 箱子在侧方，向反方向偏移 */
    if (dc != 0) {
      float delta = (dc > 0) ? -CFG_BOX_AVOID_CM : CFG_BOX_AVOID_CM;
      ox += delta;
    }
    /* Y 分量：dr != 0 → 箱子在斜上/斜下，向反方向偏移 */
    if (dr != 0) {
      /* Y轴：row增大对应world_y减小（tm_row_to_y 是反向的） */
      float delta = (dr > 0) ? CFG_BOX_AVOID_CM : -CFG_BOX_AVOID_CM;
      oy += delta;
    }
  }

  /* 钳制在 ±CFG_BOX_AVOID_CM 内，避免叠加后偏出格子 */
  if (ox >  CFG_BOX_AVOID_CM) ox =  CFG_BOX_AVOID_CM;
  if (ox < -CFG_BOX_AVOID_CM) ox = -CFG_BOX_AVOID_CM;
  if (oy >  CFG_BOX_AVOID_CM) oy =  CFG_BOX_AVOID_CM;
  if (oy < -CFG_BOX_AVOID_CM) oy = -CFG_BOX_AVOID_CM;

  *out_ox = ox;
  *out_oy = oy;
}

/* ================================================================
 * 内部辅助：逐段 GotoStep — 准备下一直线段
 * 返回 1=已准备好段（进入 goto_stage），0=全部完成
 * ================================================================ */
static uint8_t tm_prepare_next_segment(uint8_t goto_stage) {
  uint16_t idx   = g_tm.run_move_idx;
  uint16_t total = g_tm.solver_moves;

  if (idx >= total)
    return 0u;  /* 全部走完 */

  uint8_t  dir     = sokoban_get_move(idx) & 7u;
  uint16_t seg_end = idx;

  while (seg_end + 1u < total &&
         (sokoban_get_move(seg_end + 1u) & 7u) == dir) {
    seg_end++;
  }

  int16_t seg_len = (int16_t)(seg_end - idx + 1u);
  int16_t end_row = (int16_t)g_tm.player_row + (int16_t)s_dr8[dir] * seg_len;
  int16_t end_col = (int16_t)g_tm.player_col + (int16_t)s_dc8[dir] * seg_len;

  float base_x = tm_col_to_x((uint8_t)end_col);
  float base_y = tm_row_to_y((uint8_t)end_row);

  /* 绕箱侧向偏移：段起点附近有箱子时横向远离 */
  float ox = 0.0f, oy = 0.0f;
  tm_calc_box_avoid_offset(g_tm.player_row, g_tm.player_col, dir, &ox, &oy);

  g_tm.tgt_x      = base_x + ox;
  g_tm.tgt_y      = base_y + oy;
  g_tm.run_seg_end = seg_end;

  MotionControl_GotoReset(g_tm.lock_yaw);
  g_tm.sub_stage = goto_stage;
  return 1u;
}

/* ---- 逐段 GotoStep — 段完成后更新 player_row/col ---- */
static void tm_segment_advance(void) {
  uint8_t  dir     = sokoban_get_move(g_tm.run_move_idx) & 7u;
  uint16_t seg_len = g_tm.run_seg_end - g_tm.run_move_idx + 1u;

  g_tm.player_row = (uint8_t)((int16_t)g_tm.player_row +
                               (int16_t)s_dr8[dir] * (int16_t)seg_len);
  g_tm.player_col = (uint8_t)((int16_t)g_tm.player_col +
                               (int16_t)s_dc8[dir] * (int16_t)seg_len);
  g_tm.run_move_idx = g_tm.run_seg_end + 1u;
}

/* ================================================================
 * 任务1 状态机
 * ================================================================ */
static void t1_step(void) {
  switch (g_tm.sub_stage) {

  case T1_ST_SOLVE: {
    timer_clear(GPT_TIM_1);
    timer_start(GPT_TIM_1);
    sokoban_init(g_tm_level);

    tm_sync_runtime_player_for_solve(1u);

    g_tm.solver_ret = sokoban_solver_solve_once();
    g_tm.solver_moves = sokoban_get_move_count();
    g_tm.solve_elapsed_us = timer_get(GPT_TIM_1);
    timer_stop(GPT_TIM_1);

    if (g_tm.solver_ret != 0) {
      g_tm.fail_reason = TM_FAIL_SOLVER;
      g_tm.sub_stage = T1_ST_ERR;
      break;
    }

    g_tm.run_move_idx = 0u;
    tm_prepare_goto_player(T1_ST_GO_PLY);
    break;
  }

  case T1_ST_GO_PLY:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      g_tm.sub_stage = T1_ST_RUN;
    }
    break;

  case T1_ST_RUN:
    if (!tm_prepare_next_segment(T1_ST_RUN_GOTO)) {
      MotionControl_Stop();
      g_tm.sub_stage = T1_ST_DONE;
      g_tm.stage = TM_ST_DONE;
    }
    break;

  case T1_ST_RUN_GOTO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      tm_segment_advance();
      if (g_tm.run_move_idx >= g_tm.solver_moves) {
        MotionControl_Stop();
        g_tm.sub_stage = T1_ST_DONE;
        g_tm.stage = TM_ST_DONE;
      } else {
        g_tm.run_settle_tick = pit_ch2_10ms_tick;
        g_tm.sub_stage = T1_ST_RUN_SETTLE;
      }
    }
    break;

  case T1_ST_RUN_SETTLE:
    MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y);
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.run_settle_tick) >= TM_SEG_SETTLE_TICKS) {
      g_tm.sub_stage = T1_ST_RUN;
    }
    break;

  case T1_ST_ERR:
    MotionControl_Stop();
    g_tm.stage = TM_ST_ERR;
    break;

  default:
    break;
  }
}

/* ================================================================
 * 任务2/3 状态机（图案匹配，可含炸弹�?
 * ================================================================ */
static void t2_step(void) {
  switch (g_tm.sub_stage) {

  /* ----------------------------------------------------------
   * T2_ST_SCAN_BUILD：建立扫描列表，设置第一�?GotoStep 目标
   * ---------------------------------------------------------- */
  case T2_ST_SCAN_BUILD: {
    /* 同步玩家位置到关卡数据并重建求解器（确保可达性判断准确） */
    {
      uint8_t cur_pp = (uint8_t)(g_tm.player_row * TM_MAP_W + g_tm.player_col);
      for (uint16_t i = 0u; i < TM_MAP_SIZE; i++) {
        if (g_tm_level[i] == SOKOBAN_LD_PLAYER && (uint8_t)i != cur_pp) {
          g_tm_level[i] = SOKOBAN_LD_EMPTY;
        }
      }
      if (g_tm_level[cur_pp] == SOKOBAN_LD_EMPTY) {
        g_tm_level[cur_pp] = SOKOBAN_LD_PLAYER;
      }
    }
    sokoban_init(g_tm_level);

    uint8_t nb = sokoban_get_nb();
    uint8_t nt = sokoban_get_nt();
    uint8_t unscanned_total = 0u;

    g_tm.scan_cnt = 0u;
    g_tm.scan_idx = 0u;

    /* 不重置 box_pat/tgt_pat —— 保留之前轮次已识别的结果 */

    // 加入尚未识别且当前可达的箱子
    for (uint8_t bi = 0u; bi < nb && g_tm.scan_cnt < TM_MAX_SCAN; bi++) {
      if (g_tm.box_pat[bi] != TM_PAT_NONE)
        continue; /* 已识别，跳过 */
      unscanned_total++;
      uint8_t sp = sokoban_get_box_pos(bi);
      uint8_t fd = 0u;
      uint8_t stp = tm_find_stand_pos(sp, 1u, &fd);
      if (stp == 0xFFu)
        continue; /* 当前不可达（可能被墙挡住），稍后炸弹开路 */

      TM_ScanObj *o = &g_tm.scan_list[g_tm.scan_cnt++];
      o->slv_pos = sp;
      o->is_box = 1u;
      o->obj_idx = bi;
      o->stand_pos = stp;
      o->face_dir = fd;
      o->pattern = TM_PAT_NONE;
    }
    // 加入尚未识别且当前可达的目标点
    for (uint8_t ti = 0u; ti < nt && g_tm.scan_cnt < TM_MAX_SCAN; ti++) {
      if (g_tm.tgt_pat[ti] != TM_PAT_NONE)
        continue; /* 已识别，跳过 */
      unscanned_total++;
      uint8_t sp = sokoban_get_tgt_pos(ti);
      uint8_t fd = 0u;
      uint8_t stp = tm_find_stand_pos(sp, 0u, &fd);
      if (stp == 0xFFu)
        continue; /* 当前不可达 */

      TM_ScanObj *o = &g_tm.scan_list[g_tm.scan_cnt++];
      o->slv_pos = sp;
      o->is_box = 0u;
      o->obj_idx = ti;
      o->stand_pos = stp;
      o->face_dir = fd;
      o->pattern = TM_PAT_NONE;
    }

    if (unscanned_total == 0u) {
      /* 全部已识别，直接匹配 */
      g_tm.sub_stage = T2_ST_MATCH;
      break;
    }

    if (g_tm.scan_cnt > 0u) {
      /* 有可达的未识别对象 → 先扫描它们 */
      tm_sort_scan_nearest(sokoban_get_player_pos());
      g_tm.player_row = (uint8_t)(sokoban_get_player_pos() / TM_MAP_W);
      g_tm.player_col = (uint8_t)(sokoban_get_player_pos() % TM_MAP_W);
      g_tm.sub_stage = T2_ST_SCAN_PLAN;
    } else if (g_tm.has_bombs) {
      /* 所有未识别对象都不可达，需要炸弹开路 */
      g_tm.sub_stage = T2_ST_BOMB_SOLVE;
    } else {
      /* 无炸弹且无法到达 → 错误 */
      g_tm.fail_reason = TM_FAIL_SCAN_POS;
      g_tm.sub_stage = T2_ST_ERR;
    }
    break;
  }

  /* ----------------------------------------------------------
   * T2_ST_SCAN_PLAN：规划当前扫描站立格的避障路�?
   * ---------------------------------------------------------- */
  case T2_ST_SCAN_PLAN: {
    uint8_t nb = sokoban_get_nb();
    uint8_t nt = sokoban_get_nt();
    uint8_t matched_pairs = 0u;
    uint8_t used_ti[8] = {0u};

    for (uint8_t bi = 0u; bi < nb; bi++) {
      if (g_tm.box_pat[bi] == TM_PAT_NONE)
        continue;
      for (uint8_t ti = 0u; ti < nt; ti++) {
        if (used_ti[ti] || g_tm.tgt_pat[ti] == TM_PAT_NONE)
          continue;
        if (g_tm.box_pat[bi] == g_tm.tgt_pat[ti]) {
          matched_pairs++;
          used_ti[ti] = 1u;
          break;
        }
      }
    }
    /* 如果只剩�?1 组或全配对完成，自然对应，可以跳过剩下的扫描�?*/
    if (matched_pairs >= nb - 1u && nb > 0u) {
      g_tm.sub_stage = T2_ST_MATCH;
      break;
    }

    if (g_tm.scan_idx >= g_tm.scan_cnt) {
      /* 当前批次扫描完毕，回到SCAN_BUILD检查是否还有未识别对象
       * （可能需要炸弹开路后继续扫描）*/
      g_tm.sub_stage = T2_ST_SCAN_BUILD;
      break;
    }

    TM_ScanObj *cur = &g_tm.scan_list[g_tm.scan_idx];
    uint8_t start_pos = (uint8_t)(g_tm.player_row * TM_MAP_W + g_tm.player_col);
    if (start_pos == cur->stand_pos) {
      MotionControl_Stop();
      MotionControl_YawTestReset();
      g_tm.sub_stage = T2_ST_SCAN_TURN;
      break;
    }

    sokoban_init(g_tm_level);
    if (sokoban_plan_player_path(start_pos, cur->stand_pos) != 0) {
      g_tm.fail_reason = TM_FAIL_SOLVER;
      g_tm.sub_stage = T2_ST_ERR;
      break;
    }

    g_tm.solver_moves = sokoban_get_move_count();
    MotionControl_SetGotoCruiseSpeed(28.0f);  /* 扫描接近降速 */

    g_tm.run_move_idx = 0u;
    tm_prepare_goto_player(T2_ST_SCAN_GO_PLY);
    break;
  }

  case T2_ST_SCAN_GO_PLY:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      g_tm.sub_stage = T2_ST_SCAN_RUN;
    }
    break;

  case T2_ST_SCAN_RUN:
    if (!tm_prepare_next_segment(T2_ST_SCAN_RUN_GOTO)) {
      /* 所有段走完 */
      MotionControl_Stop();
      TM_ScanObj *cur = &g_tm.scan_list[g_tm.scan_idx];
      g_tm.player_row = (uint8_t)(cur->stand_pos / TM_MAP_W);
      g_tm.player_col = (uint8_t)(cur->stand_pos % TM_MAP_W);
      /* 精确对准站立格中心 */
      g_tm.tgt_x = tm_col_to_x(g_tm.player_col);
      g_tm.tgt_y = tm_row_to_y(g_tm.player_row);
      MotionControl_GotoReset(g_tm.lock_yaw);
      MotionControl_SetGotoCruiseSpeed(20.0f);
      g_tm.sub_stage = T2_ST_SCAN_ALIGN;
    }
    break;

  case T2_ST_SCAN_RUN_GOTO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      tm_segment_advance();
      if (g_tm.run_move_idx >= g_tm.solver_moves) {
        MotionControl_Stop();
        TM_ScanObj *cur = &g_tm.scan_list[g_tm.scan_idx];
        g_tm.player_row = (uint8_t)(cur->stand_pos / TM_MAP_W);
        g_tm.player_col = (uint8_t)(cur->stand_pos % TM_MAP_W);
        g_tm.tgt_x = tm_col_to_x(g_tm.player_col);
        g_tm.tgt_y = tm_row_to_y(g_tm.player_row);
        MotionControl_GotoReset(g_tm.lock_yaw);
        MotionControl_SetGotoCruiseSpeed(20.0f);
        g_tm.sub_stage = T2_ST_SCAN_ALIGN;
      } else {
        g_tm.run_settle_tick = pit_ch2_10ms_tick;
        g_tm.sub_stage = T2_ST_SCAN_RUN_SETTLE;
      }
    }
    break;

  case T2_ST_SCAN_RUN_SETTLE:
    MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y);
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.run_settle_tick) >= TM_SEG_SETTLE_TICKS) {
      g_tm.sub_stage = T2_ST_SCAN_RUN;
    }
    break;

  case T2_ST_SCAN_ALIGN:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      MotionControl_Stop();
      MotionControl_YawTestReset();
      g_tm.sub_stage = T2_ST_SCAN_TURN;
    }
    break;

  /* ----------------------------------------------------------
   * T2_ST_SCAN_TURN：原地旋转面向待识别对象
   * ---------------------------------------------------------- */
  case T2_ST_SCAN_TURN: {
    TM_ScanObj *cur = &g_tm.scan_list[g_tm.scan_idx];
    float target_yaw = tm_face_dir_to_yaw(cur->face_dir, g_tm.init_yaw);
    if (MotionControl_YawTestStep(target_yaw)) {
      MotionControl_Stop();
      g_tm.sub_stage = T2_ST_SCAN_DO;
    }
    break;
  }

  /* ----------------------------------------------------------
   * T2_ST_SCAN_DO：调用识别钩子，等待完成
   * ---------------------------------------------------------- */
  case T2_ST_SCAN_DO: {
    TM_ScanObj *cur = &g_tm.scan_list[g_tm.scan_idx];
    uint8_t pat = TM_PAT_NONE;

    int8_t ret = Hook_ScanObject(cur->slv_pos, cur->face_dir, &pat);
    if (ret != 0)
      break; /* 识别中，下帧继续 */

    /* 识别完成，记录图�?*/
    cur->pattern = pat;
    if (cur->is_box)
      g_tm.box_pat[cur->obj_idx] = pat;
    else
      g_tm.tgt_pat[cur->obj_idx] = pat;

    /* 保持当前朝向：lock_yaw 更新为当前面向角，供 GotoReset 用 */
    /* init_yaw 不变，保证后续 tm_face_dir_to_yaw 换算仍以初始方向为基准 */
    g_tm.lock_yaw = tm_face_dir_to_yaw(cur->face_dir, g_tm.init_yaw);
    /* 恢复正常巡航速度 */
    MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);

    g_tm.scan_idx++;
    g_tm.sub_stage = T2_ST_SCAN_PLAN;
    break;
  }

  /* ----------------------------------------------------------
   * T2_ST_MATCH：建立图案→索引强制匹配
   * ---------------------------------------------------------- */
  case T2_ST_MATCH: {
    uint8_t nb = sokoban_get_nb();
    uint8_t nt = sokoban_get_nt();
    uint8_t matched = 0u;
    uint8_t used_ti[8] = {0u};

    memset(g_tm.forced_assign, 0xFFu, sizeof(g_tm.forced_assign));

    for (uint8_t bi = 0u; bi < nb; bi++) {
      if (g_tm.box_pat[bi] == TM_PAT_NONE)
        continue;
      for (uint8_t ti = 0u; ti < nt; ti++) {
        if (used_ti[ti])
          continue;
        if (g_tm.tgt_pat[ti] == TM_PAT_NONE)
          continue;
        if (g_tm.box_pat[bi] == g_tm.tgt_pat[ti]) {
          g_tm.forced_assign[bi] = ti;
          used_ti[ti] = 1u;
          matched++;
          break;
        }
      }
    }

    if (matched == nb - 1u) {
      uint8_t unassigned_bi = 0xFFu, unused_ti = 0xFFu;
      for (uint8_t bi = 0u; bi < nb; bi++) {
        if (g_tm.forced_assign[bi] == 0xFFu)
          unassigned_bi = bi;
      }
      for (uint8_t ti = 0u; ti < nt; ti++) {
        if (!used_ti[ti])
          unused_ti = ti;
      }
      if (unassigned_bi != 0xFFu && unused_ti != 0xFFu) {
        g_tm.forced_assign[unassigned_bi] = unused_ti;
        used_ti[unused_ti] = 1u;
        matched++;
      }
    }

    if (matched < nb) {
      g_tm.fail_reason = TM_FAIL_NO_MATCH;
      g_tm.sub_stage = T2_ST_ERR;
      break;
    }
    g_tm.sub_stage = T2_ST_SOLVE;
    break;
  }

  /* ----------------------------------------------------------
   * T2_ST_SOLVE：强制匹配后调用求解�?
   * 任务3的炸弹逻辑�?sokoban_solve() 内部�?solve_bombs_phase() 处理�?
   * ---------------------------------------------------------- */
  case T2_ST_SOLVE: {
    timer_clear(GPT_TIM_1);
    timer_start(GPT_TIM_1);
    sokoban_init(g_tm_level);

    /* 优先使用融合位姿同步玩家起点；无融合数据时回退到当前状态�?*/
    tm_sync_runtime_player_for_solve(1u);

    /* 仅当扫描/匹配阶段产生了有效配对时才强制赋值�?
     * �?forced_assign 全为 0xFF（如手动地图测试模式下跳过了扫描），
     * 则让 sokoban_solve() 内部�?compute_assignment() 自行计算最优匹配�?*/
    {
      uint8_t nb = sokoban_get_nb();
      uint8_t has_valid = 0u;
      for (uint8_t i = 0u; i < nb; i++) {
        if (g_tm.forced_assign[i] != 0xFFu) {
          has_valid = 1u;
          break;
        }
      }
      if (has_valid) {
        sokoban_force_assignment(g_tm.forced_assign, nb);
      }
    }
    g_tm.solver_ret = sokoban_solve();
    g_tm.solver_moves = sokoban_get_move_count();
    g_tm.solve_elapsed_us = timer_get(GPT_TIM_1);
    timer_stop(GPT_TIM_1);

    if (g_tm.solver_ret != 0) {
      g_tm.fail_reason = TM_FAIL_SOLVER;
      g_tm.sub_stage = T2_ST_ERR;
      break;
    }

    g_tm.run_move_idx = 0u;
    tm_prepare_goto_player(T2_ST_GO_PLY);
    break;
  }

  case T2_ST_GO_PLY:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      g_tm.sub_stage = T2_ST_RUN;
    }
    break;

  case T2_ST_RUN:
    if (!tm_prepare_next_segment(T2_ST_RUN_GOTO)) {
      MotionControl_Stop();
      g_tm.sub_stage = T2_ST_RETURN_PLAN;
    }
    break;

  case T2_ST_RUN_GOTO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      tm_segment_advance();
      if (g_tm.run_move_idx >= g_tm.solver_moves) {
        MotionControl_Stop();
        g_tm.sub_stage = T2_ST_RETURN_PLAN;
      } else {
        g_tm.run_settle_tick = pit_ch2_10ms_tick;
        g_tm.sub_stage = T2_ST_RUN_SETTLE;
      }
    }
    break;

  case T2_ST_RUN_SETTLE:
    MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y);
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.run_settle_tick) >= TM_SEG_SETTLE_TICKS) {
      g_tm.sub_stage = T2_ST_RUN;
    }
    break;

  case T2_ST_RETURN_PLAN: {
    /* 把地图上的箱子清除，目标点标为墙（已有箱子占据，不可通行） */
    for (uint16_t i = 0; i < TM_MAP_SIZE; i++) {
      if (g_tm_level[i] == SOKOBAN_LD_BOX ||
          g_tm_level[i] == SOKOBAN_LD_BOX_TGT)
        g_tm_level[i] = SOKOBAN_LD_EMPTY;
    }
    for (uint16_t i = 0; i < TM_MAP_SIZE; i++) {
      if (g_tm_level[i] == SOKOBAN_LD_TARGET)
        g_tm_level[i] = SOKOBAN_LD_WALL;
    }
    sokoban_init(g_tm_level);

    /* 获取当前玩家网格位置 */
    uint8_t pc = tm_x_to_col(odom_x_cm);
    uint8_t pr = tm_y_to_row(odom_y_cm);
    uint8_t start_pos = (uint8_t)(pr * TM_MAP_W + pc);

    /* 用寻路距离分别试探左右两个发车点，选路程更短的 */
    static const uint8_t ret_rows[2] = {5u, 5u};
    static const uint8_t ret_cols[2] = {1u, 14u};   /* col 0/15 是外墙，用 col 1/14 */
    static const float   ret_x[2]    = {15.0f, 305.0f};

    uint16_t path_len[2] = {0xFFFFu, 0xFFFFu};
    uint8_t  saved_moves = 0u;
    uint8_t  chosen = 0u;  /* 0=左, 1=右 */

    for (uint8_t s = 0u; s < 2u; s++) {
      uint8_t tgt_pos = (uint8_t)(ret_rows[s] * TM_MAP_W + ret_cols[s]);
      if (sokoban_plan_player_path(start_pos, tgt_pos) == 0) {
        path_len[s] = sokoban_get_move_count();
      }
    }

    if (path_len[0] <= path_len[1]) {
      chosen = 0u;
    } else {
      chosen = 1u;
    }

    {
      uint8_t tgt_pos = (uint8_t)(ret_rows[chosen] * TM_MAP_W + ret_cols[chosen]);
      if (sokoban_plan_player_path(start_pos, tgt_pos) != 0 ||
          path_len[chosen] == 0xFFFFu) {
        /* 两侧寻路均失败，直线 GotoStep 兜底 */
        g_tm.tgt_x = ret_x[chosen];
        g_tm.tgt_y = 120.0f;
        g_tm.sub_stage = T2_ST_RETURN_ALIGN;
        MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
        MotionControl_GotoReset(g_tm.lock_yaw);
        break;
      }
      saved_moves = (uint8_t)sokoban_get_move_count();
    }

    g_tm.solver_moves = saved_moves;
    g_tm.run_move_idx = 0u;
    g_tm.player_row = pr;
    g_tm.player_col = pc;

    MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
    tm_prepare_goto_grid(pr, pc, T2_ST_RETURN_GO_PLY);
    break;
  }

  case T2_ST_RETURN_GO_PLY:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      g_tm.sub_stage = T2_ST_RETURN_RUN;
    }
    break;

  case T2_ST_RETURN_RUN:
    if (!tm_prepare_next_segment(T2_ST_RETURN_RUN_GOTO)) {
      /* 所有段走完，进行精确对齐 */
      MotionControl_Stop();
      float px = odom_x_cm;
      float dist_left = (px - 15.0f) * (px - 15.0f);
      float dist_right = (px - 305.0f) * (px - 305.0f);
      g_tm.tgt_x = (dist_left < dist_right) ? 15.0f : 305.0f;
      g_tm.tgt_y = 120.0f;
      g_tm.sub_stage = T2_ST_RETURN_ALIGN;
      MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
      MotionControl_GotoReset(g_tm.lock_yaw);
    }
    break;

  case T2_ST_RETURN_RUN_GOTO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      tm_segment_advance();
      if (g_tm.run_move_idx >= g_tm.solver_moves) {
        MotionControl_Stop();
        float px = odom_x_cm;
        float dist_left = (px - 15.0f) * (px - 15.0f);
        float dist_right = (px - 305.0f) * (px - 305.0f);
        g_tm.tgt_x = (dist_left < dist_right) ? 15.0f : 305.0f;
        g_tm.tgt_y = 120.0f;
        g_tm.sub_stage = T2_ST_RETURN_ALIGN;
        MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
        MotionControl_GotoReset(g_tm.lock_yaw);
      } else {
        g_tm.run_settle_tick = pit_ch2_10ms_tick;
        g_tm.sub_stage = T2_ST_RETURN_RUN_SETTLE;
      }
    }
    break;

  case T2_ST_RETURN_RUN_SETTLE:
    MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y);
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.run_settle_tick) >= TM_SEG_SETTLE_TICKS) {
      g_tm.sub_stage = T2_ST_RETURN_RUN;
    }
    break;

  case T2_ST_RETURN_ALIGN:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      MotionControl_Stop();
      g_tm.sub_stage = T2_ST_DONE;
      g_tm.stage = TM_ST_DONE;
    }
    break;

  case T2_ST_ERR:
    MotionControl_Stop();
    g_tm.stage = TM_ST_ERR;
    break;

  /* ----------------------------------------------------------
   * T2_ST_BOMB_SOLVE：（任务3）仅求解炸弹推送路�?
   * 炸弹推到墙上 �?3×3 爆炸 �?打通被围目�?
   * ---------------------------------------------------------- */
  case T2_ST_BOMB_SOLVE: {
    /* 同步玩家位置到关卡数据（扫描后机器人已移动） */
    {
      uint8_t old_pp = 0xFFu;
      for (uint16_t i = 0u; i < TM_MAP_SIZE; i++) {
        if (g_tm_level[i] == SOKOBAN_LD_PLAYER) {
          old_pp = (uint8_t)i;
          break;
        }
      }
      uint8_t cur_pp = (uint8_t)(g_tm.player_row * TM_MAP_W + g_tm.player_col);
      if (old_pp != 0xFFu && old_pp != cur_pp) {
        g_tm_level[old_pp] = SOKOBAN_LD_EMPTY;
      }
      if (g_tm_level[cur_pp] == SOKOBAN_LD_EMPTY) {
        g_tm_level[cur_pp] = SOKOBAN_LD_PLAYER;
      }
    }
    sokoban_init(g_tm_level);
    uint16_t bomb_moves = sokoban_solve_bombs_only();

    if (bomb_moves == 0u) {
      /* 无需炸弹（或炸弹已处理完），直接进入扫描 */
      g_tm.sub_stage = T2_ST_SCAN_BUILD;
      break;
    }

    /* 有炸弹移动：用 GotoStep 逐段执行
     * 注意：不更新 player_row/col，最终位置在 BOMB_RUN 完成后更新。 */
    g_tm.solver_moves = sokoban_get_move_count();
    g_tm.run_move_idx = 0u;
    tm_prepare_goto_player(T2_ST_BOMB_GO);
    break;
  }

  /* ----------------------------------------------------------
   * T2_ST_BOMB_GO：前往炸弹执行起点
   * ---------------------------------------------------------- */
  case T2_ST_BOMB_GO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      g_tm.sub_stage = T2_ST_BOMB_RUN;
    }
    break;

  /* ----------------------------------------------------------
   * T2_ST_BOMB_RUN：逐段 GotoStep 执行炸弹推送路径
   * ---------------------------------------------------------- */
  case T2_ST_BOMB_RUN:
    if (!tm_prepare_next_segment(T2_ST_BOMB_RUN_GOTO)) {
      MotionControl_Stop();

      /* 1) 计算炸弹路径执行后的玩家最终格位 */
      {
        int16_t pr = (int16_t)g_tm.player_row;
        int16_t pc = (int16_t)g_tm.player_col;
        for (uint16_t k = 0u; k < g_tm.solver_moves; k++) {
          uint8_t d = sokoban_get_move(k) & 7u;
          pr += (int16_t)s_dr8[d];
          pc += (int16_t)s_dc8[d];
        }
        /* 清除旧玩家位置 */
        uint8_t old_pos = (uint8_t)(g_tm.player_row * TM_MAP_W + g_tm.player_col);
        if (g_tm_level[old_pos] == SOKOBAN_LD_PLAYER) {
          g_tm_level[old_pos] = SOKOBAN_LD_EMPTY;
        }
        g_tm.player_row = (uint8_t)pr;
        g_tm.player_col = (uint8_t)pc;
        /* 设置新玩家位置 */
        uint8_t new_pos = (uint8_t)((uint8_t)pr * TM_MAP_W + (uint8_t)pc);
        if (g_tm_level[new_pos] == SOKOBAN_LD_EMPTY) {
          g_tm_level[new_pos] = SOKOBAN_LD_PLAYER;
        }
      }

      /* 2) 更新 g_tm_level：所有爆炸区域墙变空地（支持多炸弹） */
      {
        uint8_t det_cnt = sokoban_get_bomb_det_count();
        for (uint8_t di = 0u; di < det_cnt; di++) {
          uint8_t det = sokoban_get_bomb_det_pos(di);
          if (det != 0xFFu) {
            tm_update_level_after_bomb(det);
          }
        }
      }

      /* 3) 清除所有已引爆的炸弹（炸弹被推到墙上引爆后消失） */
      for (uint16_t i = 0u; i < TM_MAP_SIZE; i++) {
        if (g_tm_level[i] == SOKOBAN_LD_BOMB) {
          /* 检查该炸弹是否还在求解器内部存在 */
          uint8_t still_alive = 0u;
          for (uint8_t bi = 0u; bi < sokoban_get_n_bombs(); bi++) {
            if (sokoban_get_bomb_pos(bi) == (uint8_t)i) {
              still_alive = 1u;
              break;
            }
          }
          if (!still_alive) {
            g_tm_level[i] = SOKOBAN_LD_EMPTY;
          }
        }
      }

      /* 4) 重建求解器状态（墙体/可达性已变化） */
      sokoban_init(g_tm_level);

      /* 5) 更新炸弹标记：检查关卡中是否还有炸弹 */
      {
        uint8_t any_bomb = 0u;
        for (uint16_t i = 0u; i < TM_MAP_SIZE; i++) {
          if (g_tm_level[i] == SOKOBAN_LD_BOMB) {
            any_bomb = 1u;
            break;
          }
        }
        g_tm.has_bombs = any_bomb;
      }

      /* 进入扫描阶段（墙已炸开，目标现在可达） */
      g_tm.sub_stage = T2_ST_SCAN_BUILD;
    }
    break;

  case T2_ST_BOMB_RUN_GOTO:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      tm_segment_advance();
      if (g_tm.run_move_idx >= g_tm.solver_moves) {
        g_tm.sub_stage = T2_ST_BOMB_RUN; /* 回到 BOMB_RUN 触发完成逻辑 */
      } else {
        g_tm.run_settle_tick = pit_ch2_10ms_tick;
        g_tm.sub_stage = T2_ST_BOMB_RUN_SETTLE;
      }
    }
    break;

  case T2_ST_BOMB_RUN_SETTLE:
    MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y);
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.run_settle_tick) >= TM_SEG_SETTLE_TICKS) {
      g_tm.sub_stage = T2_ST_BOMB_RUN;
    }
    break;

  default:
    break;
  }
}

/* ================================================================
 * 融合导航测试 状态机（GotoStep 版）
 * 固定测试航点序列，用 GotoStep 逐点走，走完循环重来
 * ================================================================ */
#define TFUSION_TEST_WP_MAX 12u
static const uint8_t s_tfusion_gx[TFUSION_TEST_WP_MAX] = {
    3u, 13u, 13u, 3u, 3u, 6u, 10u, 10u, 6u, 6u, 8u, 8u};
static const uint8_t s_tfusion_gy[TFUSION_TEST_WP_MAX] = {
    9u, 9u, 4u, 4u, 9u, 8u, 8u, 5u, 5u, 8u, 10u, 3u};
static uint8_t s_tfusion_wp_idx = 0u;

static void tfusion_set_next_wp(void) {
  uint8_t col = tm_gx_to_col(s_tfusion_gx[s_tfusion_wp_idx]);
  uint8_t row = tm_gy_to_row(s_tfusion_gy[s_tfusion_wp_idx]);
  g_tm.tgt_x = tm_col_to_x(col);
  g_tm.tgt_y = tm_row_to_y(row);
  MotionControl_GotoReset(g_tm.lock_yaw);
}

static void tfusion_step(void) {
  switch (g_tm.sub_stage) {

  case TFUSION_ST_WAIT_PLAYER:
    s_tfusion_wp_idx = 0u;
    tfusion_set_next_wp();
    g_tm.sub_stage = TFUSION_ST_RUN;
    break;

  case TFUSION_ST_RUN:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      s_tfusion_wp_idx++;
      if (s_tfusion_wp_idx >= TFUSION_TEST_WP_MAX) {
        /* 循环：重新从第一个航点开始 */
        s_tfusion_wp_idx = 0u;
      }
      tfusion_set_next_wp();
    }
    break;

  case TFUSION_ST_DONE:
    break;

  case TFUSION_ST_ERR:
    MotionControl_Stop();
    g_tm.stage = TM_ST_ERR;
    break;

  default:
    break;
  }
}

/* ================================================================
 * 顶层：TM_Start
 * ================================================================ */
void TM_Start(float lock_yaw, uint8_t start_gx, uint8_t start_gy) {
  memset(&g_tm, 0, sizeof(g_tm));
  memset(g_tm.box_pat, TM_PAT_NONE, sizeof(g_tm.box_pat));
  memset(g_tm.tgt_pat, TM_PAT_NONE, sizeof(g_tm.tgt_pat));
  memset(g_tm.forced_assign, 0xFFu, sizeof(g_tm.forced_assign));

  g_tm.lock_yaw = lock_yaw;
  g_tm.init_yaw  = lock_yaw;
  g_tm.start_gx = start_gx;
  g_tm.start_gy = start_gy;
  g_tm.stage = TM_ST_GOTO_START;
  g_tm.task_type = TM_TASK_NONE;
  g_tm.fail_reason = TM_FAIL_NONE;
  g_tm.solver_ret = -127;

  MotionControl_SetStartPose(0u);
  MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
  MotionControl_GotoReset(lock_yaw);

  /* 计算前往地图接收起点的世界坐�?*/
  g_tm.tgt_x = tm_col_to_x(tm_gx_to_col(start_gx));
  g_tm.tgt_y = tm_row_to_y(tm_gy_to_row(start_gy));
}

/* ================================================================
 * 顶层：TM_StartWithTestMap
 * �?ASCII 地图直接初始化，跳过 GOTO_START / WAIT_MAP / PARSE
 * ================================================================ */
void TM_StartWithTestMap(float lock_yaw, const char **ascii_map) {
  uint8_t r, c;
  uint8_t box_cnt = 0u;
  uint8_t tgt_cnt = 0u;
  uint8_t wall_cnt = 0u;
  uint8_t pr = 0u, pc = 0u;

  /* ---- �?TM_Start() 的基础初始�?---- */
  memset(&g_tm, 0, sizeof(g_tm));
  memset(g_tm.box_pat, TM_PAT_NONE, sizeof(g_tm.box_pat));
  memset(g_tm.tgt_pat, TM_PAT_NONE, sizeof(g_tm.tgt_pat));
  memset(g_tm.forced_assign, 0xFFu, sizeof(g_tm.forced_assign));

  g_tm.lock_yaw = lock_yaw;
  g_tm.init_yaw  = lock_yaw;
  g_tm.fail_reason = TM_FAIL_NONE;
  g_tm.solver_ret = -127;

  MotionControl_SetStartPose(0u);
  MotionControl_SetGotoCruiseSpeed(CFG_GOTO_CRUISE_SPEED);
  MotionControl_GotoReset(lock_yaw);

  /* ---- 解析 ASCII 地图 �?g_tm_level ---- */
  memset(g_tm_level, SOKOBAN_LD_EMPTY, TM_MAP_SIZE);

  for (r = 0u; r < TM_MAP_H; r++) {
    for (c = 0u; c < TM_MAP_W; c++) {
      char ch = ascii_map[r][c];
      uint8_t pos = (uint8_t)(r * TM_MAP_W + c);

      switch (ch) {
      case '#':
        g_tm_level[pos] = SOKOBAN_LD_WALL;
        wall_cnt++;
        break;
      case '.':
        g_tm_level[pos] = SOKOBAN_LD_TARGET;
        tgt_cnt++;
        break;
      case '$':
        g_tm_level[pos] = SOKOBAN_LD_BOX;
        box_cnt++;
        break;
      case '@':
        g_tm_level[pos] = SOKOBAN_LD_PLAYER;
        pr = r;
        pc = c;
        break;
      case '*':
        g_tm_level[pos] = SOKOBAN_LD_BOMB;
        break;
      default:
        g_tm_level[pos] = SOKOBAN_LD_EMPTY;
        break;
      }
    }
  }

  g_tm.box_cnt = box_cnt;
  g_tm.tgt_cnt = tgt_cnt;
  g_tm.wall_cnt = wall_cnt;
  g_tm.player_row = pr;
  g_tm.player_col = pc;

  /* ---- 初始化求解器 ---- */
  sokoban_init(g_tm_level);

  /* ---- 炸弹检�?---- */
  g_tm.has_bombs = 0u;
  {
    uint16_t i;
    for (i = 0u; i < TM_MAP_SIZE; i++) {
      if (g_tm_level[i] == SOKOBAN_LD_BOMB) {
        g_tm.has_bombs = 1u;
        break;
      }
    }
  }

  /* ---- 自动任务类型判定 ---- */
  {
    uint8_t collinear = tm_targets_are_collinear();
    if (g_tm.has_bombs)
      g_tm.task_type = TM_TASK_3;
    else if (!collinear)
      g_tm.task_type = TM_TASK_2;
    else
      g_tm.task_type = TM_TASK_1;

    if (test_fusion_nav_flag) {
      g_tm.task_type = TM_TASK_TEST_FUSION;
    }

    g_tm.has_patterns =
        (g_tm.task_type >= TM_TASK_2 && g_tm.task_type != TM_TASK_TEST_FUSION)
            ? 1u
            : 0u;
  }

  /* ---- 直接跳到任务执行阶段 ---- */
  if (g_tm.task_type == TM_TASK_TEST_FUSION) {
    g_tm.sub_stage = 0u;
  } else if (g_tm.task_type >= TM_TASK_2) {
    /* 任务2/3统一从SCAN_BUILD开始：
     * 先扫描当前可达的箱子/目标点，遇到不可达时再触发炸弹 */
    g_tm.sub_stage = T2_ST_SCAN_BUILD;
  } else {
    g_tm.sub_stage = 0u;
  }
  g_tm.stage = TM_ST_TASK;
}

/* ================================================================
 * 顶层：TM_Step（主循环每帧调用�?
 * ================================================================ */
void TM_Step(void) {
  switch (g_tm.stage) {

  /* --------------------------------------------------------
   * 前往地图接收起点
   * -------------------------------------------------------- */
  case TM_ST_GOTO_START:
    if (MotionControl_GotoStep(g_tm.tgt_x, g_tm.tgt_y)) {
      MotionControl_Stop();
      SokobanUart_RequestMap();
      g_tm.wait_tick = pit_ch2_10ms_tick;
      g_tm.stage = TM_ST_WAIT_MAP;
    }
    break;

  /* --------------------------------------------------------
   * 等待地图（超�?8 秒报错）
   * -------------------------------------------------------- */
  case TM_ST_WAIT_MAP:
    if ((uint32_t)(pit_ch2_10ms_tick - g_tm.wait_tick) > 800u) {
      g_tm.fail_reason = TM_FAIL_MAP_TIMEOUT;
      g_tm.stage = TM_ST_ERR;
      break;
    }
    if (sokoban_map_received) {
      g_tm.stage = TM_ST_PARSE;
    }
    break;

  /* --------------------------------------------------------
   * 解析地图，自动检测任务类�?
   * -------------------------------------------------------- */
  case TM_ST_PARSE: {
    if (!sokoban_map_complete) {
      g_tm.fail_reason = TM_FAIL_MAP_INCOMPLETE;
      g_tm.stage = TM_ST_ERR;
      break;
    }

    /* 选择最佳起点格 */
    uint8_t sel_gx = g_tm.start_gx;
    uint8_t sel_gy = g_tm.start_gy;
    SokobanUart_SelectBestStartPoint(g_tm.start_gx, g_tm.start_gy, &sel_gx,
                                     &sel_gy);

    /* 构建关卡数据 */
    int8_t ret = SokobanUart_BuildLevelFromMap(
        g_tm_level, sel_gx, sel_gy, &g_tm.box_cnt, &g_tm.tgt_cnt,
        &g_tm.wall_cnt, &g_tm.player_row, &g_tm.player_col);

    if (ret < 0 || (!test_fusion_nav_flag && g_tm.box_cnt == 0u)) {
      g_tm.fail_reason = TM_FAIL_BUILD_LEVEL;
      g_tm.stage = TM_ST_ERR;
      break;
    }

    /* 初始化求解器（使 sokoban_get_nb/nt/box_pos 等可用）*/
    sokoban_init(g_tm_level);

    /* 检测炸弹：扫描关卡数组中的 LD_BOMB(0x06) �?*/
    {
      uint8_t bomb_cnt = 0u;
      for (uint16_t i = 0u; i < TM_MAP_SIZE; i++) {
        if (g_tm_level[i] == 0x06u)
          bomb_cnt++;
      }
      g_tm.has_bombs = (bomb_cnt > 0u) ? 1u : 0u;
    }

    /* ======== 自动任务类型判定 ========
     * 优先级：炸弹 > 目标点布局
     *   有炸�?         �?任务3（图�?炸弹�?
     *   目标点分�?       �?任务2（图案匹配）
     *   目标点同�?同列   �?任务1（普通推箱子�?
     * ================================== */
    {
      uint8_t collinear = tm_targets_are_collinear();

      if (g_tm.has_bombs)
        g_tm.task_type = TM_TASK_3;
      else if (!collinear)
        g_tm.task_type = TM_TASK_2;
      else
        g_tm.task_type = TM_TASK_1;

      if (test_fusion_nav_flag) {
        g_tm.task_type = TM_TASK_TEST_FUSION;
      }

      g_tm.has_patterns =
          (g_tm.task_type >= TM_TASK_2 && g_tm.task_type != TM_TASK_TEST_FUSION)
              ? 1u
              : 0u;
    }

    /* 任务2/3统一从SCAN_BUILD开始：先扫描可达目标，不可达时触发炸弹 */
    if (g_tm.task_type == TM_TASK_TEST_FUSION) {
      g_tm.wait_tick = pit_ch2_10ms_tick;
      g_tm.sub_stage = 0u;
    } else if (g_tm.task_type >= TM_TASK_2) {
      g_tm.sub_stage = T2_ST_SCAN_BUILD;
    } else {
      g_tm.sub_stage = 0u;
    }
    g_tm.stage = TM_ST_TASK;
    break;
  }

  /* --------------------------------------------------------
   * 分发到各任务
   * -------------------------------------------------------- */
  case TM_ST_TASK:
    switch (g_tm.task_type) {
    case TM_TASK_1:
      t1_step();
      break;
    case TM_TASK_2: /* 无炸弹，图案匹配 */
    case TM_TASK_3: /* 有炸弹，求解器内部处�?*/
      t2_step();
      break;
    case TM_TASK_TEST_FUSION: /* 融合导航测试 */
      tfusion_step();
      break;
    default:
      g_tm.stage = TM_ST_ERR;
      break;
    }
    break;

  case TM_ST_DONE:
  case TM_ST_ERR:
  default:
    MotionControl_Stop();
    break;
  }
}

/* ================================================================
 * TM_RebuildPath：供 special_mode=3 重执行时调用
 * 重置逐段 GotoStep 索引，使状态机重新从头执行路径
 * ================================================================ */
void TM_RebuildPath(void) {
  if (g_tm.solver_ret != 0 || g_tm.solver_moves == 0u)
    return;
  g_tm.run_move_idx = 0u;
  MotionControl_GotoReset(g_tm.lock_yaw);
}

/* ================================================================
 * TM_DrawDisplay：IPS200 状态面�?
 *
 * 不调�?ips200_clear()，通过固定宽度覆盖写防残留�?
 * 使用 6×8 小字体以容纳更多信息�?
 *
 * 显示内容说明�?
 *   TASK : 任务类型 (1=普通推�? 2=图案匹配, 3=图案+炸弹)
 *   ST   : 顶层状�?(0=去起�? 1=等地�? 2=解析, 3=执行, 4=完成, 5=出错)
 *   SUB  : 子阶�?(任务1: 0=解算,1=去起�?2=跑路�?3=完成
 *                     任务2: 0=建扫描表,1=去站立点,2=识别,3=匹配,
 *                            4=解算,5=去起�?6=跑路�?7=完成)
 *   FAIL : 失败原因 (0=�? 1=超时, 2=地图不完�? 3=建图失败,
 *                     4=求解失败, 5=找不到站立格, 6=匹配失败)
 *   RET  : 求解器返回�?(0=成功, 负数=失败)
 *   MOVES: 求解路径总步�?
 *   TIME : 求解耗时 (ms)
 *   SCAN : 扫描进度 (任务2/3时显示，当前/总数)
 *   TGT  : 当前 GotoStep 目标坐标
 *   X/Y  : 小车当前位置 (cm)
 *   YAW  : 小车当前车头朝向 (�?
 *   PLY  : 求解器玩家起�?(row, col)
 *   右侧小地�?: �?g_tm_level 直接绘制�?=�?.=目标 $=�?@=玩家 *=炸弹
 * ================================================================ */
void TM_DrawDisplay(void) {
  extern float odom_x_cm, odom_y_cm;
  extern float odom_vx, odom_vy;
  extern float eulerAngle_yaw;
  uint8_t r, c;

  ips200_set_font(IPS200_6X8_FONT);

  /* ---- �?�?y=0：任务类�?+ 阶段 ---- */
  ips200_show_string(0, 0, "TASK:");
  ips200_show_uint(30, 0, g_tm.task_type, 1);
  ips200_show_string(42, 0, "ST:");
  ips200_show_uint(60, 0, g_tm.stage, 1);
  ips200_show_string(72, 0, "SUB:");
  ips200_show_uint(96, 0, g_tm.sub_stage, 2);
  ips200_show_string(120, 0, "FAIL:");
  ips200_show_uint(150, 0, g_tm.fail_reason, 2);

  /* ---- �?�?y=10：地图统�?---- */
  ips200_show_string(0, 10, "BOX:");
  ips200_show_uint(24, 10, g_tm.box_cnt, 2);
  ips200_show_string(48, 10, "TGT:");
  ips200_show_uint(72, 10, g_tm.tgt_cnt, 2);
  ips200_show_string(96, 10, "BMB:");
  ips200_show_uint(120, 10, g_tm.has_bombs, 1);
  ips200_show_string(132, 10, "PAT:");
  ips200_show_uint(156, 10, g_tm.has_patterns, 1);

  /* ---- �?�?y=20：求解结�?---- */
  ips200_show_string(0, 20, "RET:");
  ips200_show_int(24, 20, g_tm.solver_ret, 5);
  ips200_show_string(60, 20, "MOVES:");
  ips200_show_uint(96, 20, g_tm.solver_moves, 5);

  /* ---- �?�?y=30：求解耗时 + 扫描进度 ---- */
  ips200_show_string(0, 30, "TIME:");
  ips200_show_uint(30, 30, g_tm.solve_elapsed_us, 5);
  ips200_show_string(66, 30, "us");
  if (g_tm.task_type >= TM_TASK_2) {
    ips200_show_string(90, 30, "SCAN:");
    ips200_show_uint(120, 30, g_tm.scan_idx, 2);
    ips200_show_string(132, 30, "/");
    ips200_show_uint(138, 30, g_tm.scan_cnt, 2);
  } else {
    ips200_show_string(90, 30, "           "); /* 清空扫描区域 */
  }

  /* ---- �?�?y=40：目标坐�?+ 玩家起点 ---- */
  ips200_show_string(0, 40, "TGT:");
  ips200_show_float(24, 40, g_tm.tgt_x, 6, 1);
  ips200_show_string(66, 40, ",");
  ips200_show_float(72, 40, g_tm.tgt_y, 6, 1);
  ips200_show_string(120, 40, "PLY:");
  ips200_show_uint(144, 40, g_tm.player_row, 2);
  ips200_show_string(156, 40, ",");
  ips200_show_uint(162, 40, g_tm.player_col, 2);

  /* ---- �?�?y=50：当前位�?---- */
  ips200_show_string(0, 50, "X:");
  ips200_show_float(12, 50, odom_x_cm, 6, 1);
  ips200_show_string(60, 50, "Y:");
  ips200_show_float(72, 50, odom_y_cm, 6, 1);
  ips200_show_string(120, 50, "YAW:");
  ips200_show_float(144, 50, eulerAngle_yaw, 6, 1);

  /* ---- �?�?y=60：速度 ---- */
  ips200_show_string(0, 60, "Vx:");
  ips200_show_float(18, 60, odom_vx, 6, 1);
  ips200_show_string(66, 60, "Vy:");
  ips200_show_float(84, 60, odom_vy, 6, 1);

  /* ---- �?�?y=72 起：�?g_tm_level 直接画小地图 ---- */
  /* 每格 1 个字�?(6px)  16�?96px  12�?96px */
  for (r = 0u; r < TM_MAP_H; r++) {
    char line[TM_MAP_W + 1u];
    for (c = 0u; c < TM_MAP_W; c++) {
      uint8_t cell = g_tm_level[r * TM_MAP_W + c];
      switch (cell) {
      case SOKOBAN_LD_WALL:
        line[c] = '#';
        break;
      case SOKOBAN_LD_TARGET:
        line[c] = '.';
        break;
      case SOKOBAN_LD_BOX:
        line[c] = '$';
        break;
      case SOKOBAN_LD_BOX_TGT:
        line[c] = '%';
        break;
      case SOKOBAN_LD_PLAYER:
        line[c] = '@';
        break;
      case SOKOBAN_LD_BOMB:
        line[c] = '*';
        break;
      default:
        line[c] = ' ';
        break;
      }
    }
    line[TM_MAP_W] = '\0';
    ips200_show_string(0u, (uint16)(72u + r * 8u), line);
  }

  ips200_set_font(IPS200_8X16_FONT);
}

/* ================================================================
 * Hook_ScanObject  —�?测试�?
 *
 * 行为�?
 *   到达站立格后等待 200 ms，然后用当前扫描序号（g_tm.scan_idx�?
 *   作为图案 ID 直接返回�?
 *
 *   箱子 bi �?图案 bi，目�?ti �?图案 ti
 *   这样 T2_ST_MATCH 阶段能找�?box_pat[bi] == tgt_pat[bi]�?
 *   �?forced_assign[bi] = bi，每个箱子对应同序号目标�?
 *
 * 正式上车时替换为真实识别逻辑，接口不变�?
 * ================================================================ */
int8_t Hook_ScanObject(uint8_t obj_slv_pos, uint8_t face_dir,
                       uint8_t *out_pattern) {
  static uint32_t s_start_tick = 0u;
  static uint8_t s_timing = 0u; /* 0=未开始计�?1=计时�?*/

  (void)obj_slv_pos;
  (void)face_dir;

  if (!s_timing) {
    /* 第一次调用：记录进入时刻，开�?200ms 等待 */
    s_start_tick = pit_ch2_10ms_tick;
    s_timing = 1u;
    return -1; /* 识别�?*/
  }

  /* 200 ms = 20 �?10ms tick */
  if ((uint32_t)(pit_ch2_10ms_tick - s_start_tick) < 20u) {
    return -1; /* 识别�?*/
  }

  /* 识别完成：用当前对象在求解器中的索引（obj_idx）作为图�?ID�?
   * scan_list 先排箱子再排目标，且同序号的箱子与目标应匹配�?
   * 所以：box_pat[bi] = bi，tgt_pat[ti] = ti�?
   * T2_ST_MATCH 阶段会找�?box_pat[bi] == tgt_pat[bi]，即 forced_assign[bi] =
   * bi�?*/
  if (out_pattern != NULL) {
    *out_pattern = (uint8_t)(g_tm.scan_list[g_tm.scan_idx].obj_idx);
  }

  /* 重置，准备下一次扫�?*/
  s_timing = 0u;
  return 0; /* 完成 */
}
