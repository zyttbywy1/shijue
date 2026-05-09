#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include "zf_common_headfile.h"
#include "sokoban_solver.h"

/* ================================================================
 * 几何常量（与实物场地一致）
 * ================================================================ */
#define TM_MAP_W    16u
#define TM_MAP_H    12u
#define TM_FIELD_W  320.0f
#define TM_FIELD_H  240.0f
#define TM_CELL_W   (TM_FIELD_W / (float)TM_MAP_W)
#define TM_CELL_H   (TM_FIELD_H / (float)TM_MAP_H)
#define TM_MAP_SIZE (TM_MAP_W * TM_MAP_H)

/* 求解器列坐标 → 世界 X (cm) */
static inline float tm_col_to_x(uint8_t col) {
    return TM_CELL_W * 0.5f + (float)col * TM_CELL_W;
}
/* 求解器行坐标 → 世界 Y (cm) */
static inline float tm_row_to_y(uint8_t row) {
    return TM_CELL_H * 0.5f + (float)(TM_MAP_H - 1u - row) * TM_CELL_H;
}
/* 世界 X (cm) → 求解器列（带裁剪）*/
static inline uint8_t tm_x_to_col(float x_cm) {
    int c = (int)(x_cm / TM_CELL_W);
    if (c < 0) return 0u;
    if (c >= (int)TM_MAP_W) return (uint8_t)(TM_MAP_W - 1u);
    return (uint8_t)c;
}
/* 世界 Y (cm) → 求解器行（带裁剪）*/
static inline uint8_t tm_y_to_row(float y_cm) {
    int r = (int)TM_MAP_H - 1 - (int)(y_cm / TM_CELL_H);
    if (r < 0) return 0u;
    if (r >= (int)TM_MAP_H) return (uint8_t)(TM_MAP_H - 1u);
    return (uint8_t)r;
}
/* 地图网格 Y 编号 → 求解器行 */
static inline uint8_t tm_gy_to_row(uint8_t gy) { return (uint8_t)(TM_MAP_H - gy); }
/* 地图网格 X 编号 → 求解器列 */
static inline uint8_t tm_gx_to_col(uint8_t gx) { return (uint8_t)(gx - 1u); }

/* ================================================================
 * 任务类型
 * ================================================================ */
#define TM_TASK_NONE         0u
#define TM_TASK_1            1u   /* 普通推箱子 */
#define TM_TASK_2            2u   /* 图案匹配推箱（无炸弹）*/
#define TM_TASK_3            3u   /* 图案匹配 + 炸弹 */
#define TM_TASK_TEST_FUSION  4u   /* 融合导航测试 */

/* ================================================================
 * 顶层阶段
 * ================================================================ */
#define TM_ST_GOTO_START  0u   /* 前往地图接收点 */
#define TM_ST_WAIT_MAP    1u   /* 等待 UART 地图 */
#define TM_ST_PARSE       2u   /* 解析地图，检测任务类型 */
#define TM_ST_TASK        3u   /* 分发到具体任务执行 */
#define TM_ST_DONE        4u   /* 完成 */
#define TM_ST_ERR         5u   /* 出错，停止 */

/* ================================================================
 * 任务1 子阶段
 * ================================================================ */
#define T1_ST_SOLVE    0u
#define T1_ST_GO_PLY   1u
#define T1_ST_RUN      2u
#define T1_ST_DONE     3u
#define T1_ST_ERR      4u
#define T1_ST_RUN_GOTO   5u  /* 逐段 GotoStep 执行中 */
#define T1_ST_RUN_SETTLE 6u  /* 段间等待视觉收敛 */

/* ================================================================
 * 固定路径测试 子阶段（test_fusion_nav_flag = 1）
 * ================================================================ */
#define TFUSION_ST_WAIT_PLAYER  0u  /* 初始化并设置第一个测试航点 */
#define TFUSION_ST_RUN          1u  /* GotoStep 逐点执行固定路径 */
#define TFUSION_ST_DONE         2u  /* 完成 */
#define TFUSION_ST_ERR          3u  /* 错误 */

/* ================================================================
 * 任务2/3 子阶段
 * ================================================================ */
#define T2_ST_SCAN_BUILD  0u   /* 建立扫描列表，准备第一个目标 */
#define T2_ST_SCAN_GOTO   1u   /* (废弃，保留编号) */
#define T2_ST_SCAN_DO     2u   /* 调用识别钩子 */
#define T2_ST_MATCH       3u   /* 建立图案→索引映射 */
#define T2_ST_SOLVE       4u   /* 强制匹配后求解 */
#define T2_ST_GO_PLY      5u   /* 前往玩家起点 */
#define T2_ST_RUN         6u   /* 逐段 GotoStep 执行路径 */
#define T2_ST_DONE        7u
#define T2_ST_ERR         8u

/* 任务3 炸弹优先执行阶段（扫描前处理） */
#define T2_ST_BOMB_SOLVE  9u   /* 仅求解炸弹推送路径 */
#define T2_ST_BOMB_GO     10u  /* 前往炸弹执行起点 */
#define T2_ST_BOMB_RUN    11u  /* 逐段 GotoStep 炸弹推送 */

#define T2_ST_SCAN_PLAN   12u  /* 规划前往扫描点的路径 */
#define T2_ST_SCAN_GO_PLY 13u  /* GotoStep 到扫描路径起点 */
#define T2_ST_SCAN_RUN    14u  /* 逐段 GotoStep 扫描路径 */

#define T2_ST_RETURN_PLAN 15u  /* 规划返回发车区路径 */
#define T2_ST_RETURN_GO_PLY 16u/* GotoStep 到返回路径起点 */
#define T2_ST_RETURN_RUN  17u  /* 逐段 GotoStep 返回路径 */
#define T2_ST_RETURN_ALIGN 18u /* GotoStep 精确对准发车区中心 */
#define T2_ST_SCAN_TURN   19u  /* 原地旋转面向待识别对象 */
#define T2_ST_SCAN_ALIGN  20u  /* GotoStep 精确对准扫描站立格中心 */
#define T2_ST_RUN_GOTO    21u  /* 逐段 GotoStep 执行中 */
#define T2_ST_RUN_SETTLE  22u  /* 段间等待视觉收敛 */
#define T2_ST_SCAN_RUN_GOTO   23u  /* 扫描路径逐段 GotoStep */
#define T2_ST_SCAN_RUN_SETTLE 24u  /* 扫描路径段间等待 */
#define T2_ST_RETURN_RUN_GOTO   25u /* 返回路径逐段 GotoStep */
#define T2_ST_RETURN_RUN_SETTLE 26u /* 返回路径段间等待 */
#define T2_ST_BOMB_RUN_GOTO   27u  /* 炸弹路径逐段 GotoStep */
#define T2_ST_BOMB_RUN_SETTLE 28u  /* 炸弹路径段间等待 */

/* ================================================================
 * 失败原因
 * ================================================================ */
#define TM_FAIL_NONE           0u
#define TM_FAIL_MAP_TIMEOUT    1u
#define TM_FAIL_MAP_INCOMPLETE 2u
#define TM_FAIL_BUILD_LEVEL    3u
#define TM_FAIL_SOLVER         4u
#define TM_FAIL_SCAN_POS       5u   /* 找不到有效扫描站立格 */
#define TM_FAIL_NO_MATCH       6u   /* 图案无法全部配对 */

/* ================================================================
 * 扫描对象描述子
 * ================================================================ */
#define TM_MAX_SCAN  16u   /* MAX_BOXES*2 */
#define TM_PAT_NONE  0xFFu

typedef struct {
    uint8_t slv_pos;    /* 求解器格位 MPOS = row*16+col */
    uint8_t is_box;     /* 1=箱子 0=目标点 */
    uint8_t obj_idx;    /* 在求解器中的索引（bi / ti）*/
    uint8_t stand_pos;  /* 玩家站立格（求解器格位）*/
    uint8_t face_dir;   /* 面朝方向：0=N 2=E 4=S 6=W */
    uint8_t pattern;    /* 识别到的图案 ID（TM_PAT_NONE=未识别）*/
} TM_ScanObj;

/* ================================================================
 * 主状态结构体
 * ================================================================ */
typedef struct {
    /* --- 顶层 --- */
    uint8_t  stage;
    uint8_t  task_type;
    uint8_t  fail_reason;
    uint8_t  sub_stage;

    /* --- 扫描（任务2/3）--- */
    TM_ScanObj scan_list[TM_MAX_SCAN];
    uint8_t    scan_cnt;
    uint8_t    scan_idx;

    /* --- 图案匹配 --- */
    uint8_t  box_pat[8];        /* box_pat[bi] = 图案ID */
    uint8_t  tgt_pat[8];        /* tgt_pat[ti] = 图案ID */
    uint8_t  forced_assign[8];  /* forced_assign[bi] = ti，0xFF=未匹配 */

    /* --- 运动控制 --- */
    float    tgt_x, tgt_y;       /* 当前 GotoStep 目标 (cm) */
    float    player_start_x;     /* 玩家起始世界坐标（执行阶段用）*/
    float    player_start_y;
    float    lock_yaw;   /* 运动控制用，识别后跟随当前朝向更新 */
    float    init_yaw;   /* 方向换算基准，始终等于任务启动时的朝向，不改变 */

    /* --- 求解结果 --- */
    int8_t   solver_ret;
    uint16_t solver_moves;
    uint32_t solve_elapsed_us;                /* 求解耗时(微秒) */
    uint8_t  player_row, player_col;  /* 求解器坐标系玩家起点 */

    /* --- 地图解析 --- */
    uint8_t  box_cnt, tgt_cnt, wall_cnt;
    uint8_t  has_bombs;    /* 1=任务3 */
    uint8_t  has_patterns; /* 1=任务2或3 */
    uint32_t wait_tick;

    /* --- 起始格编号 --- */
    uint8_t  start_gx, start_gy;

    /* --- 逐段执行 (segment GotoStep) --- */
    uint16_t run_move_idx;      /* 当前段起始 move 索引 */
    uint16_t run_seg_end;       /* 当前段末尾 move 索引 */
    uint32_t run_settle_tick;   /* 段间等待开始 tick */
} TaskManager;

/* 关卡数据缓冲（由 task_manager.c 管理）*/
extern uint8_t      g_tm_level[TM_MAP_SIZE];
extern TaskManager  g_tm;
extern uint8_t      test_fusion_nav_flag;

/* ================================================================
 * 公开接口
 * ================================================================ */

/* special_mode 切换到2时调用，重置全部状态 */
void TM_Start(float lock_yaw, uint8_t start_gx, uint8_t start_gy);

/* 手动测试地图入口：用 ASCII 字符串地图直接初始化，跳过 UART 阶段。
 * ascii_map: 每行一个字符串，共 TM_MAP_H (12) 行，每行 TM_MAP_W (16) 个字符。
 *   '#' = 墙, '-' = 空地, '.' = 目标, '$' = 箱子,
 *   '@' = 玩家, '*' = 炸弹
 * 调用后 TM_Step() 直接从任务执行阶段开始。 */
void TM_StartWithTestMap(float lock_yaw, const char **ascii_map);

/* 主循环每帧调用，驱动状态机 */
void TM_Step(void);

/* 重置逐段 GotoStep 索引，重新从头执行路径（special_mode=3 重执行时使用）*/
void TM_RebuildPath(void);

/* 查询指定世界坐标处的墙壁邻接：wall_x=1 表示左右有墙，wall_y=1 表示上下有墙 */
void TM_GetWallAdjFlags(float x_cm, float y_cm, uint8_t *wall_x, uint8_t *wall_y);

/* IPS200 状态面板 */
void TM_DrawDisplay(void);

/* ================================================================
 * 用户实现的识别钩子
 * ================================================================
 * 当玩家已到达 stand_pos、面朝 face_dir 时，每帧由 TM_Step 调用。
 *
 * 参数：
 *   obj_slv_pos  被识别对象的求解器格位（MPOS）
 *   face_dir     0=N 2=E 4=S 6=W
 *   out_pattern  [out] 0~254 有效图案ID
 *
 * 返回：0=识别完成，-1=仍在进行
 */
int8_t Hook_ScanObject(uint8_t obj_slv_pos, uint8_t face_dir,
                       uint8_t *out_pattern);

#endif /* TASK_MANAGER_H */