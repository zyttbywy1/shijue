
/*=============================================================================
 *  推箱路径规划器（MCU 友好版，中文注释增强）
 *
 *  一、地图与坐标约定
 *  - 固定地图大小：16x12
 *  - 最外圈必须是墙，实际可玩区域是 14x10
 *  - 全局位置统一用一维下标 p 表示：p = r * MAP_W + c
 *
 *  二、规则约定（与代码实现强绑定）
 *  1) 玩家行走是 8 方向（N/NE/E/SE/S/SW/W/NW）
 *  2) 推箱仅允许 4 方向（N/E/S/W）
 *  3) 箱子被推到“任一存活目标点”时，箱子和该目标立即消失
 *  4) 目标点本身不阻挡玩家行走
 *  5) 对于“指定目标搜索”，箱子不能经过其它目标点
 *  6) 贴墙箱子优先匹配贴墙目标（启发式偏好，不是硬约束）
 *
 *  三、算法总流程（给新手的读码路线）
 *  A. sokoban_init()
 *     读取关卡 -> 建立 base_map/tgt_map/初始状态
 *  B. compute_assignment()
 *     用位掩码 DP 计算“箱子-目标”匹配倾向
 *  C. solve_one_box()
 *     先按启发式顺序尝试解决一个箱子（常规快路径）
 *  D. 若卡住：solve_dfs_clear_order() + solve_dfs_push_steps()
 *     用 DFS 兜底提高解图成功率
 *  E. 输出 out_moves[]（0~7），供执行层逐步下发
 *
 *  四、实时模式（静态地图 + 实时箱子/玩家位置）
 *  - 先调用 sokoban_solver_prepare() 做一次全局准备
 *  - 每帧调用 sokoban_solver_update_state() 更新传感器状态
 *  - 每帧调用 sokoban_solver_plan_next() 只取“下一步方向”
 *
 *  五、资源建议（RT1064 级别）
 *  - 该实现静态内存占用远小于 1MB RAM，适合在 MCU 端运行
 *=============================================================================*/

#include <stdint.h>
#include <string.h>

/* ITCM/DTCM 放置宏：GCC 与 IAR 分别适配 */
#if defined(__ICCARM__)
#define ITCM_FUNC  _Pragma("location=\".itcm.text\"")
#define DTCM_DATA  _Pragma("location=\".dtcm.bss\"")
#define HOT_FUNC
#define ALWAYS_INLINE inline
#elif defined(__GNUC__)
#define ITCM_FUNC  __attribute__((section(".itcm.text"), noinline))
#define DTCM_DATA  __attribute__((section(".dtcm.bss")))
#define HOT_FUNC   __attribute__((hot))
#define ALWAYS_INLINE inline __attribute__((always_inline))
#else
#define ITCM_FUNC
#define DTCM_DATA
#define HOT_FUNC
#define ALWAYS_INLINE inline
#endif

/*-----------------------------------------------------------------------------
 * 第1节：常量定义
 *---------------------------------------------------------------------------*/
#define MAP_W         16
#define MAP_H         12
#define MAP_SZ        192

#define PLAY_R1        1
#define PLAY_R2       10
#define PLAY_C1        1
#define PLAY_C2       14

#define MAX_BOXES      8
#define MAX_MOVES   8192

#define PUSH_POOL   4096

#define NO_POS      0xFF
#define NO_NODE     0xFFFF
#define NO_TARGET   0xFF
#define UNREACHABLE  0xFFFFu

#define INF_COST   0x3FFFFFFFu

/* base_map[] 的标志位 */
#define CF_WALL     0x01
#define CF_TARGET   0x02

/* level_data 输入编码 */
#define LD_WALL     0x01
#define LD_TARGET   0x02
#define LD_BOX      0x03
#define LD_PLAYER   0x04
#define LD_BOX_TGT  0x05
#define LD_BOMB     0x06

/*-----------------------------------------------------------------------------
 * 第2节：位置工具函数
 *---------------------------------------------------------------------------*/
/* 防守：确保地图大小不溢出 uint8_t */
_Static_assert(MAP_W * MAP_H <= 256, "Map size must fit in uint8_t");

static inline uint8_t MPOS(uint8_t r, uint8_t c) { return (uint8_t)(r * MAP_W + c); }
static inline uint8_t MROW(uint8_t p)           { return (uint8_t)(p / MAP_W); }
static inline uint8_t MCOL(uint8_t p)           { return (uint8_t)(p % MAP_W); }

static inline uint8_t in_play(uint8_t r, uint8_t c) {
    return (r >= PLAY_R1 && r <= PLAY_R2 && c >= PLAY_C1 && c <= PLAY_C2);
}

/*-----------------------------------------------------------------------------
 * 第3节：方向定义
 *---------------------------------------------------------------------------*/
/* 玩家 8 方向：N NE E SE S SW W NW */
static const int8_t MDR[8] = {-1,-1, 0, 1, 1, 1, 0,-1};
static const int8_t MDC[8] = { 0, 1, 1, 1, 0,-1,-1,-1};

/* 推箱 4 方向：N E S W */
static const int8_t PDR[4] = {-1, 0, 1, 0};
static const int8_t PDC[4] = { 0, 1, 0,-1};

/* 推箱方向 -> 玩家移动方向编码 */
static const uint8_t PD2MD[4] = {0, 2, 4, 6};

/* 8 方向一维位置增量（MAP_W = 16）*/
static const int8_t DELTA8[8] = {
    (int8_t)(-16),  /* N  */
    (int8_t)(-15),  /* NE */
    (int8_t)(  1),  /* E  */
    (int8_t)( 17),  /* SE */
    (int8_t)( 16),  /* S  */
    (int8_t)( 15),  /* SW */
    (int8_t)( -1),  /* W  */
    (int8_t)(-17),  /* NW */
};

/* 4 方向推箱增量 */
static const int8_t DELTA4[4] = {
    (int8_t)(-16), /* N */
    (int8_t)(  1), /* E */
    (int8_t)( 16), /* S */
    (int8_t)( -1), /* W */
};

/* 斜向时两侧格子的增量（同行目标列 / 目标行同列）*/
static const int8_t DIAG_S1[8] = { 0,  1, 0,  1, 0, -1, 0, -1 };  /* Δcol */
static const int8_t DIAG_S2[8] = { 0,-16, 0, 16, 0, 16, 0,-16 };  /* Δrow */

/*-----------------------------------------------------------------------------
 * 第4节：全局游戏状态
 *---------------------------------------------------------------------------*/
typedef struct {
    uint8_t nb;
    uint8_t nt;
    uint8_t box_pos[MAX_BOXES];
    uint8_t tgt_pos[MAX_BOXES];
    uint8_t box_alive;          /* bit i = 1 表示第 i 个箱子仍存在 */
    uint8_t tgt_alive;          /* bit i = 1 表示第 i 个目标仍存在 */
    uint8_t player;
    uint8_t assign[MAX_BOXES];  /* 每个箱子的目标匹配偏好 */
    uint8_t order[MAX_BOXES];   /* 当前轮的箱子处理顺序 */
    uint8_t order_cnt;
    uint8_t n_bombs;
    uint8_t bomb_pos[MAX_BOXES];
    uint8_t bomb_alive;
} SState;

DTCM_DATA static uint8_t base_map[MAP_SZ];
DTCM_DATA static uint8_t tgt_map[MAP_SZ];  /* 0=无目标；否则为目标索引+1 */
static SState G;
static uint8_t cached_assign[MAX_BOXES];
static uint8_t cached_assign_ready;
static uint8_t record_solution_assign;
static uint8_t prep_bak_tgt_map[MAP_SZ];
static uint16_t chain_buf[PUSH_POOL];
/* 每个格子预计算“静态墙体下是否允许 8 向移动”的位图。
    bit0/1/2/3/4/5/6/7 对应 N/NE/E/SE/S/SW/W/NW。 */
DTCM_DATA static uint8_t step8_wall_ok[MAP_SZ];

static uint8_t out_moves[MAX_MOVES];
static uint16_t out_cnt;
static uint8_t bomb_phase_called;
static uint8_t bomb_phase_progressed;
static uint8_t last_bomb_detonate_pos;
static uint8_t bomb_det_history[MAX_BOXES];
static uint8_t bomb_det_count;
static uint8_t solution_uses_bomb;
static uint8_t bomb_backtrack_enabled = 1;
static uint16_t bomb_push_bfs(uint8_t bomb_idx, const uint8_t *occ,
                              uint8_t *detonate_pos, uint8_t allow_any_wall,
                              const uint8_t *detonate_ban);

/*-----------------------------------------------------------------------------
 * 第5节：玩家行走 BFS 缓冲
 *---------------------------------------------------------------------------*/
#define VIS_SZ 24 /* 192 / 8 */
DTCM_DATA static uint8_t  pv[VIS_SZ];
DTCM_DATA static uint8_t  pq[MAP_SZ];
DTCM_DATA static uint8_t  pp_prev[MAP_SZ];
DTCM_DATA static uint8_t  pp_dir[MAP_SZ];
DTCM_DATA static uint8_t  pp_dist[MAP_SZ];

/* 高频可达性判断缓冲：用于 push_bfs 节点级 flood-fill，避免每个方向重复 BFS。 */
DTCM_DATA static uint8_t reach_vis[VIS_SZ];
DTCM_DATA static uint8_t reach_q[MAP_SZ];

/* 非路径型 BFS 的复用缓存（当前实现非可重入）。 */
DTCM_DATA static uint8_t can_vis[VIS_SZ];
DTCM_DATA static uint8_t can_q[MAP_SZ];
DTCM_DATA static uint8_t bomb_metric_valid[MAP_SZ];
DTCM_DATA static uint8_t bomb_metric_cache[MAP_SZ];

/* 注意：pv/pq/pp_prev/pp_dir/pp_dist 与 push_bfs 的队列缓存都是全局复用缓存，
    当前实现不是可重入的（不可在中断/多线程并发调用）。 */

#define PVIS_CLR()    memset(pv, 0, VIS_SZ)
#define PVIS_SET(p)   (pv[(p) >> 3] |= (uint8_t)(1u << ((p) & 7)))
#define PVIS_GET(p)   (pv[(p) >> 3] &  (uint8_t)(1u << ((p) & 7)))

/*-----------------------------------------------------------------------------
 * 第6节：推箱 BFS 状态空间
 * 状态编码：state = canonical_player * MAP_SZ + box_pos
 * 说明：canonical_player 是玩家在当前连通域里的“规范代表点”，
 *      用于减少等价状态重复搜索。
 *---------------------------------------------------------------------------*/
#define PUSH_ST(cp, bp)  ((uint16_t)((cp) * MAP_SZ + (bp)))
#define PST_BOX(s)       ((uint8_t)((s) % MAP_SZ))
#define PST_PLY(s)       ((uint8_t)((s) / MAP_SZ))

#define PS_VIS_SZ 4608
static uint8_t ps_vis[PS_VIS_SZ];

#define PSVIS_SET(s)  (ps_vis[(s) >> 3] |= (uint8_t)(1u << ((s) & 7)))
#define PSVIS_GET(s)  (ps_vis[(s) >> 3] &  (uint8_t)(1u << ((s) & 7)))

typedef struct {
    uint16_t state;
    uint16_t parent;
    uint16_t depth;
    uint8_t  push_dir;
    uint8_t  push_from;
} PNode;

static PNode    ppool[PUSH_POOL];
static uint16_t  qnodes[PUSH_POOL];
static uint16_t  pp_cnt;
static uint8_t   push_prune_enabled = 1;

/* 将匹配 DP 的父节点数组放到静态区，避免 MCU 栈占用过大。 */
static int8_t  parent_t_static[MAX_BOXES + 1][1u << MAX_BOXES];
static uint8_t parent_mask_static[MAX_BOXES + 1][1u << MAX_BOXES];
static uint32_t dp_static[1u << MAX_BOXES];
static uint32_t ndp_static[1u << MAX_BOXES];
/* 注意：以下两个静态缓冲用于 DFS 递归函数中 build_occ_excluding 调用。
   由于 solve_dfs_clear_order 和 solve_dfs_push_steps 不会同时深层递归，
   可以共用这两个缓冲。但要防止与其它 BFS 调用冲突——目前代码路径安全。 */
static uint8_t  occ_clear_order[MAP_SZ];
static uint8_t  occ_push_steps[MAP_SZ];
static uint8_t  static_corner_deadlock[MAP_SZ];

/* 注意：chain_buf 被 reconstruct_push 和 first_step_from_goal 两个函数共用。
   当前调用拓扑保证它们不会嵌套执行（reconstruct_push 在主循环中单独执行，
   first_step_from_goal 仅在 plan_runtime_next_move 内被调用）。
   若未来代码重构可能导致嵌套调用，务必改为函数栈上局部数组或加互斥机制。 */

/*-----------------------------------------------------------------------------
 * 第7节：辅助函数
 *---------------------------------------------------------------------------*/
static ALWAYS_INLINE uint8_t manh(uint8_t a, uint8_t b) {
    int8_t dr = (int8_t)MROW(a) - (int8_t)MROW(b);
    int8_t dc = (int8_t)MCOL(a) - (int8_t)MCOL(b);
    if (dr < 0) dr = (int8_t)(-dr);
    if (dc < 0) dc = (int8_t)(-dc);
    return (uint8_t)(dr + dc);
}

static inline uint8_t wall_adj_mask(uint8_t p) {
    uint8_t r = MROW(p), c = MCOL(p), m = 0;
    if (r == PLAY_R1) m |= 1;  /* north */
    if (c == PLAY_C2) m |= 2;  /* east  */
    if (r == PLAY_R2) m |= 4;  /* south */
    if (c == PLAY_C1) m |= 8;  /* west  */
    return m;
}

static inline uint8_t target_index_at(uint8_t p) {
    return tgt_map[p] ? (uint8_t)(tgt_map[p] - 1) : NO_TARGET;
}

static void rebuild_step8_wall_ok(void) {
    for (uint8_t p = 0; p < MAP_SZ; p++) {
        uint8_t r = MROW(p);
        uint8_t c = MCOL(p);
        uint8_t mask = 0u;

        for (uint8_t d = 0; d < 8; d++) {
            int8_t nr = (int8_t)r + MDR[d];
            int8_t nc = (int8_t)c + MDC[d];
            if ((uint8_t)nr >= MAP_H || (uint8_t)nc >= MAP_W) continue;

            uint8_t np = MPOS((uint8_t)nr, (uint8_t)nc);
            if (base_map[np] & CF_WALL) continue;

            if (d == 1 || d == 3 || d == 5 || d == 7) {
                uint8_t p1 = MPOS(r, (uint8_t)nc);
                uint8_t p2 = MPOS((uint8_t)nr, c);
                if (base_map[p1] & CF_WALL) continue;
                if (base_map[p2] & CF_WALL) continue;
            }

            mask |= (uint8_t)(1u << d);
        }

        step8_wall_ok[p] = mask;
    }
}

static void rebuild_corner_deadlock_map(void) {
    memset(static_corner_deadlock, 0, MAP_SZ);
    for (uint8_t rr = PLAY_R1; rr <= PLAY_R2; rr++) {
        for (uint8_t cc = PLAY_C1; cc <= PLAY_C2; cc++) {
            uint8_t center = (uint8_t)(rr * MAP_W + cc);
            if (base_map[center] & CF_WALL) continue;
            if (base_map[center] & CF_TARGET) continue;

            uint8_t north = (base_map[(uint8_t)(((uint8_t)(rr - 1u)) * MAP_W + cc)] & CF_WALL) != 0;
            uint8_t south = (base_map[(uint8_t)(((uint8_t)(rr + 1u)) * MAP_W + cc)] & CF_WALL) != 0;
            uint8_t east = (base_map[(uint8_t)(rr * MAP_W + (uint8_t)(cc + 1u))] & CF_WALL) != 0;
            uint8_t west = (base_map[(uint8_t)(rr * MAP_W + (uint8_t)(cc - 1u))] & CF_WALL) != 0;

            if ((north || south) && (east || west)) {
                static_corner_deadlock[center] = 1;
            }
        }
    }
}

static void build_occ_excluding(uint8_t skip_bi, uint8_t *occ) {
    memset(occ, 0, MAP_SZ);
    for (uint8_t i = 0; i < G.nb; i++) {
        if (!((G.box_alive >> i) & 1)) continue;
        if (i == skip_bi) continue;
        occ[G.box_pos[i]] = 1;
    }
    for (uint8_t i = 0; i < G.n_bombs; i++) {
        if ((G.bomb_alive >> i) & 1) {
            occ[G.bomb_pos[i]] = 1;
        }
    }
}

static void build_occ_for_bomb(uint8_t skip_bomb_i, uint8_t *occ) {
    memset(occ, 0, MAP_SZ);
    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) {
            occ[G.box_pos[i]] = 1;
        }
    }
    for (uint8_t i = 0; i < G.n_bombs; i++) {
        if (i == skip_bomb_i) continue;
        if ((G.bomb_alive >> i) & 1) {
            occ[G.bomb_pos[i]] = 1;
        }
    }
}

static ALWAYS_INLINE uint8_t is_walkable(uint8_t p, uint8_t box_at, const uint8_t *occ) {
    if (base_map[p] & CF_WALL) return 0;
    if (p == box_at) return 0;
    if (occ[p]) return 0;
    return 1;
}

/*-----------------------------------------------------------------------------
 * 第8节：玩家 8 方向 BFS
 * 返回最短距离，并写入 prev/dir/dist 以便后续重建路径。
 *---------------------------------------------------------------------------*/
ITCM_FUNC HOT_FUNC static uint16_t bfs8(uint8_t src, uint8_t dst, uint8_t box_at, const uint8_t *occ) {
    if (src == dst) return 0;
    PVIS_CLR();
    uint16_t head = 0, tail = 0;
    pq[tail++] = src;
    PVIS_SET(src);
    pp_prev[src] = NO_POS;
    pp_dist[src] = 0;

    while (head != tail) {
        uint8_t cur = pq[head++];
        if (cur == dst) return pp_dist[cur];

        uint8_t wall_ok = step8_wall_ok[cur];

        for (uint8_t d = 0; d < 8; d++) {
            if (!(wall_ok & (uint8_t)(1u << d))) continue;

            uint8_t np = (uint8_t)((int8_t)cur + DELTA8[d]);
            if (PVIS_GET(np)) continue;
            if (np == box_at || occ[np]) continue;

            if (d & 1u) {
                uint8_t s1 = (uint8_t)((int8_t)cur + DIAG_S1[d]);
                uint8_t s2 = (uint8_t)((int8_t)cur + DIAG_S2[d]);
                if (s1 == box_at || occ[s1]) continue;
                if (s2 == box_at || occ[s2]) continue;
            }

            PVIS_SET(np);
            pp_prev[np] = cur;  /* 保护：队列满则放弃，后续任何读取都会检查 PVIS */
            pp_dir[np] = d;
            pp_dist[np] = (uint8_t)(pp_dist[cur] + 1u);
            if (tail >= MAP_SZ) return UNREACHABLE;  /* 保护：队列满则放弃，后续任何读取都会检查 PVIS */
            pq[tail++] = np;
        }
    }
    return UNREACHABLE;
}

/* 8 向 flood-fill：输出可达位图（不记录路径）。 */
static void fill_reach8(uint8_t src, uint8_t box_at, const uint8_t *occ,
                        uint8_t *vis, uint8_t *q) {
    memset(vis, 0, VIS_SZ);
    uint16_t head = 0, tail = 0;

    q[tail++] = src;
    vis[src >> 3] |= (uint8_t)(1u << (src & 7));

    while (head != tail) {
        uint8_t cur = q[head++];
        uint8_t wall_ok = step8_wall_ok[cur];

        for (uint8_t d = 0; d < 8; d++) {
            if (!(wall_ok & (uint8_t)(1u << d))) continue;

            uint8_t np = (uint8_t)((int8_t)cur + DELTA8[d]);
            if (vis[np >> 3] & (uint8_t)(1u << (np & 7))) continue;
            if (np == box_at || occ[np]) continue;

            if (d & 1u) {
                uint8_t s1 = (uint8_t)((int8_t)cur + DIAG_S1[d]);
                uint8_t s2 = (uint8_t)((int8_t)cur + DIAG_S2[d]);
                if (s1 == box_at || occ[s1]) continue;
                if (s2 == box_at || occ[s2]) continue;
            }

            vis[np >> 3] |= (uint8_t)(1u << (np & 7));
            if (tail >= MAP_SZ) {
                return;
            }
            q[tail++] = np;
        }
    }
}

static uint16_t emit_path(uint8_t src, uint8_t dst, uint8_t box_at, const uint8_t *occ) {
    uint16_t len = bfs8(src, dst, box_at, occ);
    if (len == UNREACHABLE) return UNREACHABLE;
    if ((uint32_t)out_cnt + len >= MAX_MOVES) return UNREACHABLE;

    uint8_t tmp[MAP_SZ];
    uint8_t tl = 0;
    uint8_t cur = dst;
    while (cur != src) {
        /* 安全检查：防止野指针或死循环（pp_prev 未初始化等） */
        if (cur == NO_POS || tl >= MAP_SZ) return UNREACHABLE;
        tmp[tl++] = pp_dir[cur];
        cur = pp_prev[cur];
    }
    for (int16_t i = (int16_t)tl - 1; i >= 0; i--) {
        out_moves[out_cnt++] = tmp[i];
    }
    return len;
}

/*-----------------------------------------------------------------------------
 * 第9节：玩家规范位置
 * 含义：在当前可达连通域中，取“最小下标位置”作为玩家等价代表。
 * 目的：同一连通域中玩家具体站哪格不重要，压缩状态数。
 *---------------------------------------------------------------------------*/
ITCM_FUNC HOT_FUNC static uint8_t canonical_player(uint8_t player, uint8_t box_at, const uint8_t *occ) {
    memset(can_vis, 0, VIS_SZ);
    uint16_t head = 0, tail = 0;
    uint8_t minp = player;

    can_q[tail++] = player;
    can_vis[player >> 3] |= (uint8_t)(1u << (player & 7));

    while (head != tail) {
        uint8_t cur = can_q[head++];
        if (cur < minp) minp = cur;
        uint8_t wall_ok = step8_wall_ok[cur];

        for (uint8_t d = 0; d < 8; d++) {
            if (!(wall_ok & (uint8_t)(1u << d))) continue;

            uint8_t np = (uint8_t)((int8_t)cur + DELTA8[d]);
            if (can_vis[np >> 3] & (uint8_t)(1u << (np & 7))) continue;
            if (np == box_at || occ[np]) continue;
            if (d & 1u) {
                uint8_t s1 = (uint8_t)((int8_t)cur + DIAG_S1[d]);
                uint8_t s2 = (uint8_t)((int8_t)cur + DIAG_S2[d]);
                if (s1 == box_at || occ[s1]) continue;
                if (s2 == box_at || occ[s2]) continue;
            }
            can_vis[np >> 3] |= (uint8_t)(1u << (np & 7));
            if (tail >= MAP_SZ) {
                /* 防守返回：队列容量等于全图格子数，触发说明已接近全图可达。 */
                return minp;
            }
            can_q[tail++] = np;
        }
    }
    return minp;
}

/*-----------------------------------------------------------------------------
 * 第10节：可推性判断与死锁剪枝
 *---------------------------------------------------------------------------*/
static uint8_t pushable_mask(uint8_t pos, const uint8_t *occ) {
    uint8_t mask = 0;
    uint8_t r = MROW(pos), c = MCOL(pos);

    for (uint8_t d = 0; d < 4; d++) {
        int8_t dr = (int8_t)r + PDR[d];
        int8_t dc = (int8_t)c + PDC[d];
        int8_t ar = (int8_t)r - PDR[d];
        int8_t ac = (int8_t)c - PDC[d];

        if (!in_play((uint8_t)dr, (uint8_t)dc)) continue;
        if (!in_play((uint8_t)ar, (uint8_t)ac)) continue;

        uint8_t np = MPOS((uint8_t)dr, (uint8_t)dc);
        uint8_t ap = MPOS((uint8_t)ar, (uint8_t)ac);

        if (base_map[np] & CF_WALL) continue;
        if (base_map[ap] & CF_WALL) continue;
        if (occ[np]) continue;
        if (occ[ap]) continue;

        mask |= (uint8_t)(1u << d);
    }
    return mask;
}

static uint8_t any_alive_target_on_row(uint8_t row) {
    for (uint8_t i = 0; i < G.nt; i++) {
        if (!((G.tgt_alive >> i) & 1)) continue;
        if (MROW(G.tgt_pos[i]) == row) return 1;
    }
    return 0;
}

static uint8_t any_alive_target_on_col(uint8_t col) {
    for (uint8_t i = 0; i < G.nt; i++) {
        if (!((G.tgt_alive >> i) & 1)) continue;
        if (MCOL(G.tgt_pos[i]) == col) return 1;
    }
    return 0;
}

static uint8_t is_push_deadlock(uint8_t new_box_pos, const uint8_t *occ) {
    /* 如果一个箱子在该位置完全没有可推方向，则只有“当前位置本身是目标点”才可接受。 */
    uint8_t pm = pushable_mask(new_box_pos, occ);
    if (pm == 0) {
        return (target_index_at(new_box_pos) == NO_TARGET);
    }

     /* 轴向约束剪枝：
         - 若箱子只能沿东西推，则其所在行上至少应有存活目标
         - 若箱子只能沿南北推，则其所在列上至少应有存活目标
         注意：这里检查所有存活目标，而不是仅检查 assign 匹配目标。 */
    uint8_t can_ns = (uint8_t)(pm & 0x05); /* N or S */
    uint8_t can_ew = (uint8_t)(pm & 0x0A); /* E or W */

    uint8_t row = MROW(new_box_pos);
    uint8_t col = MCOL(new_box_pos);

    if (!can_ns && can_ew) {
        if (!any_alive_target_on_row(row)) return 1;
    } else if (can_ns && !can_ew) {
        if (!any_alive_target_on_col(col)) return 1;
    }

    return 0;
}

/*-----------------------------------------------------------------------------
 * 第11节：推箱搜索（核心）
 *
 * goal_ti 的含义：
 *   - NO_TARGET：只要能到任意存活目标就算成功
 *   - 其它值    ：只允许到指定目标，其它目标点视为终止禁区
 *
 * hit_ti：实际命中的目标索引
 * 返回值：
 *   - 成功：目标节点在 ppool[] 中的索引
 *   - 失败：NO_NODE
 *---------------------------------------------------------------------------*/
ITCM_FUNC HOT_FUNC static uint16_t push_bfs(uint8_t bi, uint8_t goal_ti, const uint8_t *occ, uint8_t *hit_ti) {
    for (uint16_t _ci = 0; _ci < pp_cnt; _ci++) {
        uint16_t _s = ppool[_ci].state;
        ps_vis[_s >> 3] &= (uint8_t)~(1u << (_s & 7));
    }
    pp_cnt = 0;

    uint16_t head = 0, tail = 0;

    uint8_t box_start = G.box_pos[bi];
    uint8_t ply_start = G.player;

    uint8_t can0 = canonical_player(ply_start, box_start, occ);
    uint16_t s0 = PUSH_ST(can0, box_start);

    PSVIS_SET(s0);
    ppool[0] = (PNode){s0, NO_NODE, 0, 0xFF, ply_start};
    qnodes[tail++] = 0;
    pp_cnt = 1;

    while (head != tail) {
        uint16_t ni = qnodes[head++];

        PNode *node = &ppool[ni];
        uint8_t bp = PST_BOX(node->state);
        uint8_t cp = PST_PLY(node->state);

        /* 节点级一次 flood-fill：替代每个方向各跑一次 bfs8_reach。 */
        fill_reach8(cp, bp, occ, reach_vis, reach_q);

        for (uint8_t d = 0; d < 4; d++) {
            uint8_t nbp = (uint8_t)((int8_t)bp + DELTA4[d]);
            if (base_map[nbp] & CF_WALL) continue;
            if (occ[nbp]) continue; /* 其它箱子阻挡 */

                /* 箱子一旦被推到目标点就立即终止。
                    若是“指定目标搜索”，则其它目标点一律禁止进入。 */
            uint8_t ti_at = target_index_at(nbp);
            if (goal_ti != NO_TARGET) {
                if (ti_at != NO_TARGET && ti_at != goal_ti) {
                    continue;
                }
            }

            uint8_t app = (uint8_t)((int8_t)bp - DELTA4[d]);

            if (!is_walkable(app, bp, occ)) continue;
            if (!(reach_vis[app >> 3] & (uint8_t)(1u << (app & 7)))) continue;

            if (goal_ti != NO_TARGET) {
                if (ti_at == goal_ti) {
                    /* 直接命中目标：无需继续扩展，立即返回。 */
                    if (hit_ti) *hit_ti = goal_ti;
                    if ((uint32_t)out_cnt + 1 >= MAX_MOVES) return NO_NODE;
                    if (pp_cnt >= PUSH_POOL) return NO_NODE;
                    ppool[pp_cnt] = (PNode){PUSH_ST((uint8_t)bp, nbp), ni, (uint16_t)(node->depth + 1), d, app};
                    return pp_cnt++;
                }
            } else {
                if (ti_at != NO_TARGET) {
                    if (hit_ti) *hit_ti = ti_at;
                    if ((uint32_t)out_cnt + 1 >= MAX_MOVES) return NO_NODE;
                    if (pp_cnt >= PUSH_POOL) return NO_NODE;
                    ppool[pp_cnt] = (PNode){PUSH_ST((uint8_t)bp, nbp), ni, (uint16_t)(node->depth + 1), d, app};
                    return pp_cnt++;
                }
            }

            /* 动态死锁剪枝：仅对非终止位置执行，避免剪掉合法终点。 */
            if (push_prune_enabled && nbp != box_start) {
                if (static_corner_deadlock[nbp]) continue;
                if (is_push_deadlock(nbp, occ)) continue;
            }

            uint8_t ncan = canonical_player(bp, nbp, occ);
            uint16_t nst = PUSH_ST(ncan, nbp);
            if (PSVIS_GET(nst)) continue;

            if (pp_cnt >= PUSH_POOL) return NO_NODE;
            PSVIS_SET(nst);
            ppool[pp_cnt] = (PNode){nst, ni, (uint16_t)(node->depth + 1), d, app};
            pp_cnt++;
            if (tail >= PUSH_POOL) return NO_NODE;
            qnodes[tail++] = (uint16_t)(pp_cnt - 1);
        }
    }

    return NO_NODE;
}

/*-----------------------------------------------------------------------------
 * 第12节：路径重建
 * 将 push_bfs 的节点链条还原为实际执行动作：
 * 1) 玩家先走到推箱起点
 * 2) 执行一次推箱动作
 * 3) 重复直到命中目标
 *---------------------------------------------------------------------------*/
static int8_t reconstruct_push(uint16_t goal_ni, uint8_t bi, const uint8_t *occ,
                               uint8_t hit_ti) {
    uint16_t *chain = chain_buf;
    uint16_t clen = 0;
    uint16_t ni = goal_ni;

    while (ppool[ni].parent != NO_NODE) {
        chain[clen++] = ni;
        ni = ppool[ni].parent;
        if (clen >= PUSH_POOL) return -1;
    }

    uint8_t cur_player = G.player;
    uint8_t cur_box = G.box_pos[bi];

    for (int16_t i = (int16_t)clen - 1; i >= 0; i--) {
        PNode *node = &ppool[chain[i]];
        uint8_t push_dir = node->push_dir;
        uint8_t push_from = node->push_from;

        if (emit_path(cur_player, push_from, cur_box, occ) == UNREACHABLE) {
            return -2;
        }

        if ((uint32_t)out_cnt + 1 >= MAX_MOVES) return -3;
        out_moves[out_cnt++] = PD2MD[push_dir];

        cur_player = cur_box;
        int8_t nr = (int8_t)MROW(cur_box) + PDR[push_dir];
        int8_t nc = (int8_t)MCOL(cur_box) + PDC[push_dir];
        cur_box = MPOS((uint8_t)nr, (uint8_t)nc);
    }

    /* 保险校验：最终箱子必须落在命中的目标上。 */
    if (target_index_at(cur_box) != hit_ti) {
        return -4;
    }

    if (record_solution_assign) {
        cached_assign[bi] = hit_ti;
    }

    /* 规则“箱到点即消失”：同步更新箱子与目标存活位图。 */
    G.player = cur_player;
    G.box_alive &= (uint8_t)~(1u << bi);
    G.tgt_alive &= (uint8_t)~(1u << hit_ti);
    tgt_map[cur_box] = 0;
    G.box_pos[bi] = cur_box;
    G.assign[bi] = NO_TARGET;
    cached_assign[bi] = NO_TARGET;

    return 0;
}

/*-----------------------------------------------------------------------------
 * 第13节：初始化辅助
 *---------------------------------------------------------------------------*/
static void remove_initial_overlaps(void) {
    /* 若箱子初始就在目标点上，按规则二者立即消失。 */
    for (uint8_t bi = 0; bi < G.nb; bi++) {
        if (!((G.box_alive >> bi) & 1)) continue;
        uint8_t bp = G.box_pos[bi];
        uint8_t ti = target_index_at(bp);
        if (ti != NO_TARGET && ((G.tgt_alive >> ti) & 1)) {
            G.box_alive &= (uint8_t)~(1u << bi);
            G.tgt_alive &= (uint8_t)~(1u << ti);
            tgt_map[bp] = 0;
        }
    }
}

static void build_assignment_lists(uint8_t *box_ids, uint8_t *tgt_ids, uint8_t *bn, uint8_t *tn) {
    *bn = 0;
    *tn = 0;
    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) box_ids[(*bn)++] = i;
    }
    for (uint8_t i = 0; i < G.nt; i++) {
        if ((G.tgt_alive >> i) & 1) tgt_ids[(*tn)++] = i;
    }
}

static uint32_t pair_penalty(uint8_t box_p, uint8_t tgt_p) {
    uint8_t bw = wall_adj_mask(box_p) != 0;
    uint8_t tw = wall_adj_mask(tgt_p) != 0;

    /* Hard preference:
       wall box -> wall target best,
       wall box -> inner target worse,
       inner box -> wall target mildly worse,
       inner -> inner best.
    */
    if (bw && tw) return 0;
    if (bw && !tw) return 24;
    if (!bw && tw) return 8;
    return 0;
}

/*-----------------------------------------------------------------------------
 * 第14节：位掩码 DP 匹配（箱子 -> 目标）
 *
 * 目标：在当前状态下给每个箱子分配一个目标，最小化总成本。
 * 成本：推箱步数主导 + 贴墙偏好惩罚。
 * 返回：
 *   0   匹配成功
 *  <0   匹配失败（无可行匹配或中间状态不可达）
 *---------------------------------------------------------------------------*/

static int8_t compute_assignment(void) {
    uint8_t box_ids[MAX_BOXES];
    uint8_t tgt_ids[MAX_BOXES];
    uint8_t bn = 0, tn = 0;
    build_assignment_lists(box_ids, tgt_ids, &bn, &tn);

    memset(G.assign, 0xFF, sizeof(G.assign));

    if (bn == 0) return 0;
    if (bn != tn) return -1; /* 正常关卡里箱子数与目标数应一致 */

    uint8_t occ[MAP_SZ];
    uint32_t cost[MAX_BOXES][MAX_BOXES];

    for (uint8_t bii = 0; bii < bn; bii++) {
        uint8_t bi = box_ids[bii];
        build_occ_excluding(bi, occ);

        for (uint8_t tji = 0; tji < tn; tji++) {
            uint8_t tj = tgt_ids[tji];
            uint8_t hit = NO_TARGET;
            uint16_t goal = push_bfs(bi, tj, occ, &hit);
            if (goal == NO_NODE) {
                cost[bii][tji] = INF_COST;
                continue;
            }

            uint16_t pushes = ppool[goal].depth;
            cost[bii][tji] = ((uint32_t)pushes << 4) + pair_penalty(G.box_pos[bi], G.tgt_pos[tj]);
        }
    }

    /* 对目标集合做位掩码 DP，并记录父节点用于回溯还原匹配结果。 */
    uint32_t *dp = dp_static;
    uint32_t *ndp = ndp_static;
    int8_t (*parent_t)[1u << MAX_BOXES] = parent_t_static;
    uint8_t (*parent_mask)[1u << MAX_BOXES] = parent_mask_static;

    for (uint16_t m = 0; m < (1u << tn); m++) {
        dp[m] = INF_COST;
    }
    dp[0] = 0;

    for (uint8_t layer = 0; layer < bn; layer++) {
        for (uint16_t m = 0; m < (1u << tn); m++) {
            ndp[m] = INF_COST;
            parent_t[layer + 1][m] = -1;
            parent_mask[layer + 1][m] = 0;
        }

        for (uint16_t mask = 0; mask < (1u << tn); mask++) {
            if (dp[mask] >= INF_COST) continue;
            for (uint8_t tji = 0; tji < tn; tji++) {
                if (mask & (1u << tji)) continue;
                uint32_t c = cost[layer][tji];
                if (c >= INF_COST) continue;
                uint16_t nm = (uint16_t)(mask | (1u << tji));
                uint32_t nv = dp[mask] + c;
                if (nv < ndp[nm]) {
                    ndp[nm] = nv;
                    parent_t[layer + 1][nm] = (int8_t)tji;
                    parent_mask[layer + 1][nm] = (uint8_t)mask;
                }
            }
        }

        for (uint16_t m = 0; m < (1u << tn); m++) dp[m] = ndp[m];
    }

    uint16_t full = (uint16_t)((1u << tn) - 1u);
    if (dp[full] >= INF_COST) return -2;

    uint16_t mask = full;
    for (int8_t layer = (int8_t)bn; layer >= 1; layer--) {
        int8_t picked = parent_t[layer][mask];
        if (picked < 0) return -3;
        uint8_t prev_mask = parent_mask[layer][mask];
        uint8_t bi = box_ids[(uint8_t)(layer - 1)];
        uint8_t tj = tgt_ids[(uint8_t)picked];
        G.assign[bi] = tj;
        mask = prev_mask;
    }

    return 0;
}

static void compute_order(uint8_t last_pushed_box) {
    uint8_t box_ids[MAX_BOXES];
    uint8_t tgt_ids[MAX_BOXES];
    uint8_t bn = 0, tn = 0;
    build_assignment_lists(box_ids, tgt_ids, &bn, &tn);

    uint32_t score[MAX_BOXES];

    for (uint8_t i = 0; i < MAX_BOXES; i++) score[i] = INF_COST;

    for (uint8_t bii = 0; bii < bn; bii++) {
        uint8_t bi = box_ids[bii];
        build_occ_excluding(bi, occ_push_steps);
        uint8_t pos = G.box_pos[bi];

        /* 只做启发式排序，不再重复搜索可达目标，避免每轮多出大量 BFS。 */
        uint8_t pm = pushable_mask(pos, occ_push_steps);
        uint32_t base = 0u;

        if (pm == 0) {
            base += 0u;
        } else if (wall_adj_mask(pos)) {
            base += 10u; /* 极大幅度削减，仅保留 10 分差作为同距离时的破局(Tie-breaker)条件 */
        } else {
            base += 20u;
        }

        uint8_t assign_idx = G.assign[bi];
        if (assign_idx != NO_TARGET) {
            base += (uint32_t)manh(pos, G.tgt_pos[assign_idx]) * 2u;
        }

        if (assign_idx == NO_TARGET) {
            base += 48u;
        }

        /* 绝对的王权：玩家到箱子的距离！1 格距离 = 1000 分！
           彻底杜绝舍近求远的可能，哪怕远处有靠墙的箱子也绝对不理。 */
        uint8_t player_dist = manh(pos, G.player);
        base += (uint32_t)player_dist * 1000u;

        /* 强力粘性：保持一口气推到底（10000 分超级护航） */
        if (bi == last_pushed_box) {
            if (base >= 10000u) base -= 10000u;
            else base = 0;
        }

        score[bi] = base;
    }

    G.order_cnt = 0;
    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) G.order[G.order_cnt++] = i;
    }

    for (uint8_t i = 1; i < G.order_cnt; i++) {
        uint8_t key = G.order[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && score[G.order[j]] > score[key]) {
            G.order[j + 1] = G.order[j];
            j--;
        }
        G.order[j + 1] = key;
    }

}

/*-----------------------------------------------------------------------------
 * 第16节：单轮推进一个箱子
 * 策略：按顺序尝试，当前箱子不通就换下一个（轮转）。
 *---------------------------------------------------------------------------*/
static int8_t solve_one_box(void) {
    uint8_t box_ids[MAX_BOXES];
    uint8_t tgt_ids[MAX_BOXES];
    uint8_t bn = 0, tn = 0;
    build_assignment_lists(box_ids, tgt_ids, &bn, &tn);

    if (bn == 0) return 0;

    uint8_t occ[MAP_SZ];

    for (uint8_t pass = 0; pass < 2; pass++) {
        push_prune_enabled = (uint8_t)(pass == 0);

        for (uint8_t oi = 0; oi < G.order_cnt; oi++) {
            uint8_t bi = G.order[oi];
            if (!((G.box_alive >> bi) & 1)) continue;

            build_occ_excluding(bi, occ);

            uint8_t hit = NO_TARGET;
            uint16_t goal = push_bfs(bi, NO_TARGET, occ, &hit);
            if (goal == NO_NODE) continue;

            if (reconstruct_push(goal, bi, occ, hit) == 0) {
                push_prune_enabled = 1;
                return 1; /* 本轮有实质进展 */
            }
        }
    }

    push_prune_enabled = 1;
    return -1; /* 当前轮无可推进箱子 */
}

/*-----------------------------------------------------------------------------
 * 第16B节：按“清箱顺序”回溯 DFS（第一层兜底）
 * 当贪心卡住时，尝试改变箱子处理顺序。
 *---------------------------------------------------------------------------*/
static uint16_t best_clear_out_cnt = 0xFFFFu;
static uint8_t best_clear_out_moves[MAX_MOVES];

static void solve_dfs_clear_order_optimal(uint8_t depth) {
    uint8_t alive = 0;
    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) alive++;
    }
    if (alive == 0) {
        if (out_cnt < best_clear_out_cnt) {
            best_clear_out_cnt = out_cnt;
            memcpy(best_clear_out_moves, out_moves, out_cnt);
        }
        return;
    }
    if (depth >= MAX_BOXES) return;

    /* 剪枝：如果当前步数已经超过已找到的最优解，直接放弃这个分支 */
    if (out_cnt >= best_clear_out_cnt) return;

    uint8_t *occ = occ_clear_order;

    compute_order(0xFFu);

    for (uint8_t oi = 0; oi < G.order_cnt; oi++) {
        uint8_t bi = G.order[oi];
        if (!((G.box_alive >> bi) & 1)) continue;

        build_occ_excluding(bi, occ);

        SState bak_G = G;
        uint16_t bak_out = out_cnt;

        uint8_t progressed = 0;

        for (uint8_t pass = 0; pass < 2 && !progressed; pass++) {
            push_prune_enabled = (uint8_t)(pass == 0);
            uint8_t hit = NO_TARGET;
            uint16_t goal = push_bfs(bi, NO_TARGET, occ, &hit);
            if (goal == NO_NODE) continue;

            if (reconstruct_push(goal, bi, occ, hit) == 0) {
                progressed = 1;
            }
        }

        push_prune_enabled = 1;

        if (!progressed) {
            G = bak_G;
            out_cnt = bak_out;
            continue;
        }

        solve_dfs_clear_order_optimal((uint8_t)(depth + 1));

        G = bak_G;
        out_cnt = bak_out;
    }

    push_prune_enabled = 1;
}

/*-----------------------------------------------------------------------------
 * 第16C节：按“单步推箱动作”回溯 DFS（第二层兜底）
 * 解决必须先做中间搬运、无法直接清箱的复杂场景。
 *---------------------------------------------------------------------------*/
#define DFS_PUSH_MAX_DEPTH   96
#define DFS_PUSH_NODE_BUDGET 250000u

static uint32_t dfs_nodes;
static uint8_t  dfs_hash_path[DFS_PUSH_MAX_DEPTH][16];
static uint16_t dfs_hash_sig[DFS_PUSH_MAX_DEPTH];

static inline uint16_t fp_hash16(const uint8_t fp[16]) {
    /* FNV-1a 16-bit hash (初值改为显式转换，避免截断警告) */
    uint16_t h = (uint16_t)0x811Cu;
    for (uint8_t i = 0; i < 16; i++) {
        h ^= fp[i];
        h = (uint16_t)(h * 167u + 31u);
    }
    return h;
}

static void state_fingerprint(uint8_t out[16]) {
    memset(out, 0, 16);
    out[0] = G.player;
    out[1] = G.box_alive;
    out[2] = G.tgt_alive;
    out[3] = G.nb;
    out[4] = G.nt;
    for (uint8_t i = 0; i < G.nb; i++) {
        out[5 + i] = G.box_pos[i];
    }
}

static uint8_t fingerprint_in_path(uint8_t depth, const uint8_t fp[16], uint16_t sig) {
    for (uint8_t d = 0; d < depth; d++) {
        if (dfs_hash_sig[d] != sig) continue;
        if (memcmp(dfs_hash_path[d], fp, 16) == 0) return 1;
    }
    return 0;
}

/* 前向声明：供实时规划兜底路径调用。 */
int8_t sokoban_solve(void);
static uint16_t bomb_push_bfs(uint8_t bomb_idx, const uint8_t *occ,
                              uint8_t *detonate_pos, uint8_t allow_any_wall,
                              const uint8_t *detonate_ban);
static void rebuild_corner_deadlock_map(void);

/*-----------------------------------------------------------------------------
 * 第16D节：炸弹逻辑
 *---------------------------------------------------------------------------*/
static uint8_t count_enclosed_targets(void) {
    uint8_t visited[MAP_SZ];
    memset(visited, 0, MAP_SZ);
    uint8_t q[MAP_SZ];
    uint16_t head = 0, tail = 0;

    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) {
            uint8_t p = G.box_pos[i];
            if (!visited[p]) {
                visited[p] = 1;
                q[tail++] = p;
            }
        }
    }

    while(head != tail) {
        uint8_t cur = q[head++];
        uint8_t r = MROW(cur), c = MCOL(cur);
        for(uint8_t d=0; d<4; d++) {
            int8_t nr = (int8_t)r + PDR[d];
            int8_t nc = (int8_t)c + PDC[d];
            if (!in_play((uint8_t)nr, (uint8_t)nc)) continue;
            uint8_t np = MPOS((uint8_t)nr, (uint8_t)nc);
            if (base_map[np] & CF_WALL) continue;
            if (!visited[np]) {
                visited[np] = 1;
                q[tail++] = np;
            }
        }
    }

    uint8_t enclosed = 0;
    for (uint8_t i = 0; i < G.nt; i++) {
        if ((G.tgt_alive >> i) & 1) {
            if (!visited[G.tgt_pos[i]]) {
                enclosed++;
            }
        }
    }
    return enclosed;
}

static uint8_t get_min_dist_to_enclosed_targets(void) {
    uint8_t visited[MAP_SZ];
    memset(visited, 0, MAP_SZ);
    uint8_t q[MAP_SZ];
    uint16_t head = 0, tail = 0;

    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) {
            uint8_t p = G.box_pos[i];
            if (!visited[p]) {
                visited[p] = 1;
                q[tail++] = p;
            }
        }
    }

    while(head != tail) {
        uint8_t cur = q[head++];
        uint8_t r = MROW(cur), c = MCOL(cur);
        for(uint8_t d=0; d<4; d++) {
            int8_t nr = (int8_t)r + PDR[d];
            int8_t nc = (int8_t)c + PDC[d];
            if (!in_play((uint8_t)nr, (uint8_t)nc)) continue;
            uint8_t np = MPOS((uint8_t)nr, (uint8_t)nc);
            if (base_map[np] & CF_WALL) continue;
            if (!visited[np]) {
                visited[np] = 1;
                q[tail++] = np;
            }
        }
    }

    uint8_t min_dist = 255;
    for (uint8_t i = 0; i < G.nt; i++) {
        if ((G.tgt_alive >> i) & 1) {
            uint8_t tp = G.tgt_pos[i];
            if (!visited[tp]) {
                for (uint8_t p = 0; p < MAP_SZ; p++) {
                    if (visited[p]) {
                        uint8_t dist = manh(p, tp);
                        if (dist < min_dist) min_dist = dist;
                    }
                }
            }
        }
    }
    return min_dist;
}

static uint8_t any_box_can_hit_target(void) {
    uint8_t occ[MAP_SZ];
    for (uint8_t bi = 0; bi < G.nb; bi++) {
        if (!((G.box_alive >> bi) & 1)) continue;
        build_occ_excluding(bi, occ);
        uint8_t hit = NO_TARGET;
        if (push_bfs(bi, NO_TARGET, occ, &hit) != NO_NODE) {
            return 1;
        }
    }
    return 0;
}

typedef struct {
    SState G;
    uint8_t base_map[MAP_SZ];
    uint8_t tgt_map[MAP_SZ];
    uint8_t step8_wall_ok[MAP_SZ];
    uint8_t static_corner_deadlock[MAP_SZ];
    uint8_t cached_assign[MAX_BOXES];
    uint8_t cached_assign_ready;
    uint8_t record_solution_assign;
    uint8_t bomb_phase_called;
    uint8_t bomb_phase_progressed;
    uint8_t last_bomb_detonate_pos;
    uint8_t bomb_det_history[MAX_BOXES];
    uint8_t bomb_det_count;
    uint8_t solution_uses_bomb;
    uint16_t out_cnt;
} SolveBackup;

#define SOLVE_BACKUP_STACK_DEPTH 6
/* 备份栈：替代栈上大对象，兼顾 sokoban_solve 的嵌套调用场景。 */
DTCM_DATA static SolveBackup solve_backup_stack[SOLVE_BACKUP_STACK_DEPTH];
static uint8_t solve_backup_sp;

static SolveBackup *solve_backup_push(void) {
    if (solve_backup_sp >= SOLVE_BACKUP_STACK_DEPTH) {
        return NULL;
    }
    return &solve_backup_stack[solve_backup_sp++];
}

static void solve_backup_pop(void) {
    if (solve_backup_sp > 0) {
        solve_backup_sp--;
    }
}

static void save_solve_backup(SolveBackup *bak) {
    bak->G = G;
    memcpy(bak->base_map, base_map, MAP_SZ);
    memcpy(bak->tgt_map, tgt_map, MAP_SZ);
    memcpy(bak->step8_wall_ok, step8_wall_ok, MAP_SZ);
    memcpy(bak->static_corner_deadlock, static_corner_deadlock, MAP_SZ);
    memcpy(bak->cached_assign, cached_assign, sizeof(cached_assign));
    bak->cached_assign_ready = cached_assign_ready;
    bak->record_solution_assign = record_solution_assign;
    bak->bomb_phase_called = bomb_phase_called;
    bak->bomb_phase_progressed = bomb_phase_progressed;
    bak->last_bomb_detonate_pos = last_bomb_detonate_pos;
    memcpy(bak->bomb_det_history, bomb_det_history, sizeof(bomb_det_history));
    bak->bomb_det_count = bomb_det_count;
    bak->solution_uses_bomb = solution_uses_bomb;
    bak->out_cnt = out_cnt;
}

static void restore_solve_backup(const SolveBackup *bak) {
    G = bak->G;
    memcpy(base_map, bak->base_map, MAP_SZ);
    memcpy(tgt_map, bak->tgt_map, MAP_SZ);
    memcpy(step8_wall_ok, bak->step8_wall_ok, MAP_SZ);
    memcpy(static_corner_deadlock, bak->static_corner_deadlock, MAP_SZ);
    memcpy(cached_assign, bak->cached_assign, sizeof(cached_assign));
    cached_assign_ready = bak->cached_assign_ready;
    record_solution_assign = bak->record_solution_assign;
    bomb_phase_called = bak->bomb_phase_called;
    bomb_phase_progressed = bak->bomb_phase_progressed;
    last_bomb_detonate_pos = bak->last_bomb_detonate_pos;
    memcpy(bomb_det_history, bak->bomb_det_history, sizeof(bomb_det_history));
    bomb_det_count = bak->bomb_det_count;
    solution_uses_bomb = bak->solution_uses_bomb;
    out_cnt = bak->out_cnt;
}

static int8_t reconstruct_bomb_push(uint16_t goal_ni, uint8_t bi, const uint8_t *occ, uint8_t detonate_pos) {
    uint16_t *chain = chain_buf;
    uint16_t clen = 0;
    uint16_t ni = goal_ni;

    while (ppool[ni].parent != NO_NODE) {
        chain[clen++] = ni;
        ni = ppool[ni].parent;
        if (clen >= PUSH_POOL) return -1;
    }

    uint8_t cur_player = G.player;
    uint8_t cur_bomb = G.bomb_pos[bi];

    for (int16_t i = (int16_t)clen - 1; i >= 0; i--) {
        PNode *node = &ppool[chain[i]];
        uint8_t push_dir = node->push_dir;
        uint8_t push_from = node->push_from;

        if (emit_path(cur_player, push_from, cur_bomb, occ) == UNREACHABLE) {
            return -2;
        }

        if ((uint32_t)out_cnt + 1 >= MAX_MOVES) return -3;
        out_moves[out_cnt++] = PD2MD[push_dir];

        cur_player = cur_bomb;
        int8_t nr = (int8_t)MROW(cur_bomb) + PDR[push_dir];
        int8_t nc = (int8_t)MCOL(cur_bomb) + PDC[push_dir];
        cur_bomb = MPOS((uint8_t)nr, (uint8_t)nc);
    }

    G.player = cur_player;
    G.bomb_alive &= (uint8_t)~(1u << bi);
    solution_uses_bomb = 1;
    
    last_bomb_detonate_pos = detonate_pos;
    if (bomb_det_count < MAX_BOXES)
        bomb_det_history[bomb_det_count++] = detonate_pos;
    uint8_t bomb_row0 = MROW(detonate_pos);
    uint8_t bomb_col0 = MCOL(detonate_pos);
    for (int8_t dr = -1; dr <= 1; dr++) {
        for (int8_t dc = -1; dc <= 1; dc++) {
            uint8_t er = (uint8_t)((int8_t)bomb_row0 + dr);
            uint8_t ec = (uint8_t)((int8_t)bomb_col0 + dc);
            if (er > 0 && er < MAP_H - 1 && ec > 0 && ec < MAP_W - 1) {
                uint8_t ep = MPOS(er, ec);
                base_map[ep] &= (uint8_t)~CF_WALL;
            }
        }
    }
    
    rebuild_step8_wall_ok();
    rebuild_corner_deadlock_map();
    
    return 0;
}

static void sort_bomb_candidates(uint8_t *order, uint8_t order_cnt) {
    for (uint8_t i = 1; i < order_cnt; i++) {
        uint8_t key = order[i];
        uint8_t key_pos = G.bomb_pos[key];
        uint8_t key_best = 0xFFu;
        for (uint8_t ti = 0; ti < G.nt; ti++) {
            if (!((G.tgt_alive >> ti) & 1)) continue;
            uint8_t d = manh(key_pos, G.tgt_pos[ti]);
            if (d < key_best) key_best = d;
        }

        int8_t j = (int8_t)i - 1;
        while (j >= 0) {
            uint8_t cur = order[j];
            uint8_t cur_pos = G.bomb_pos[cur];
            uint8_t cur_best = 0xFFu;
            for (uint8_t ti = 0; ti < G.nt; ti++) {
                if (!((G.tgt_alive >> ti) & 1)) continue;
                uint8_t d = manh(cur_pos, G.tgt_pos[ti]);
                if (d < cur_best) cur_best = d;
            }
            if (cur_best <= key_best) break;
            order[j + 1] = order[j];
            j--;
        }
        order[j + 1] = key;
    }
}

static int8_t try_bomb_backtracking_from_root(void) {
    uint8_t banned_det[MAP_SZ];
    memset(banned_det, 0, MAP_SZ);

    uint8_t order[MAX_BOXES];
    uint8_t order_cnt = 0;
    for (uint8_t bi = 0; bi < G.n_bombs; bi++) {
        if (!((G.bomb_alive >> bi) & 1)) continue;
        order[order_cnt++] = bi;
    }
    sort_bomb_candidates(order, order_cnt);

    bomb_backtrack_enabled = 0;

    for (uint8_t iter = 0; iter < 8; iter++) {
        uint8_t found_any = 0;

        for (uint8_t oi = 0; oi < order_cnt; oi++) {
            uint8_t bi = order[oi];
            if (!((G.bomb_alive >> bi) & 1)) continue;

            uint8_t occ[MAP_SZ];
            build_occ_for_bomb(bi, occ);

            uint8_t detonate_pos = NO_POS;
            uint16_t goal = bomb_push_bfs(bi, occ, &detonate_pos, 0, banned_det);
            if (goal == NO_NODE) {
                goal = bomb_push_bfs(bi, occ, &detonate_pos, 1, banned_det);
            }
            if (goal == NO_NODE || detonate_pos == NO_POS) {
                continue;
            }

            SolveBackup *bak = solve_backup_push();
            if (bak == NULL) {
                bomb_backtrack_enabled = 1;
                return -1;
            }
            save_solve_backup(bak);

            if (reconstruct_bomb_push(goal, bi, occ, detonate_pos) != 0) {
                restore_solve_backup(bak);
                solve_backup_pop();
                banned_det[detonate_pos] = 1;
                continue;
            }

            int8_t ret = sokoban_solve();
            if (ret == 0) {
                solve_backup_pop();
                bomb_backtrack_enabled = 1;
                return 0;
            }

            restore_solve_backup(bak);
            solve_backup_pop();
            banned_det[detonate_pos] = 1;
            found_any = 1;
        }

        if (!found_any) break;
    }

    bomb_backtrack_enabled = 1;
    return -1;
}

static uint16_t bomb_push_bfs(uint8_t bomb_idx, const uint8_t *occ,
                              uint8_t *detonate_pos, uint8_t allow_any_wall,
                              const uint8_t *detonate_ban) {
    for (uint16_t _ci = 0; _ci < pp_cnt; _ci++) {
        uint16_t _s = ppool[_ci].state;
        ps_vis[_s >> 3] &= (uint8_t)~(1u << (_s & 7));
    }
    pp_cnt = 0;

    uint16_t head = 0, tail = 0;
    uint8_t bomb_start = G.bomb_pos[bomb_idx];
    uint8_t ply_start = G.player;

    uint8_t can0 = canonical_player(ply_start, bomb_start, occ);
    uint16_t s0 = PUSH_ST(can0, bomb_start);

    PSVIS_SET(s0);
    ppool[0] = (PNode){s0, NO_NODE, 0, 0xFF, ply_start};
    qnodes[tail++] = 0;
    pp_cnt = 1;

    uint8_t initial_metric = get_min_dist_to_enclosed_targets();
    if (initial_metric == 255) return NO_NODE;
    memset(bomb_metric_valid, 0, MAP_SZ);

    while (head != tail) {
        uint16_t ni = qnodes[head++];
        PNode *node = &ppool[ni];
        uint8_t bp = PST_BOX(node->state);
        uint8_t cp = PST_PLY(node->state);

        /* 节点级一次可达集计算：避免 4 个方向重复 bfs8_reach。 */
        fill_reach8(cp, bp, occ, reach_vis, reach_q);

        for (uint8_t d = 0; d < 4; d++) {
            uint8_t nbp = (uint8_t)((int8_t)bp + DELTA4[d]);
            uint8_t is_wall = (base_map[nbp] & CF_WALL) != 0;
            uint8_t det_r = MROW(nbp);
            uint8_t det_c = MCOL(nbp);

            if (!is_wall && occ[nbp]) continue; 

            uint8_t app = (uint8_t)((int8_t)bp - DELTA4[d]);
            if (!is_walkable(app, bp, occ)) continue;
            if (!(reach_vis[app >> 3] & (uint8_t)(1u << (app & 7)))) continue;

            if (is_wall) {
                if (det_r == 0 || det_r == MAP_H - 1 || det_c == 0 || det_c == MAP_W - 1) {
                    continue;
                }
                if (detonate_ban && detonate_ban[nbp]) {
                    continue;
                }
                uint8_t new_metric;
                if (bomb_metric_valid[nbp]) {
                    new_metric = bomb_metric_cache[nbp];
                } else {
                    uint8_t bak_map[9];
                    uint8_t p_list[9];
                    uint8_t p_cnt = 0;
                    for (int8_t dr = -1; dr <= 1; dr++) {
                        for (int8_t dc = -1; dc <= 1; dc++) {
                            uint8_t er = (uint8_t)((int8_t)det_r + dr);
                            uint8_t ec = (uint8_t)((int8_t)det_c + dc);
                            if (er > 0 && er < MAP_H - 1 && ec > 0 && ec < MAP_W - 1) {
                                uint8_t ep = MPOS(er, ec);
                                p_list[p_cnt] = ep;
                                bak_map[p_cnt] = base_map[ep];
                                base_map[ep] &= (uint8_t)~CF_WALL;
                                p_cnt++;
                            }
                        }
                    }

                    new_metric = get_min_dist_to_enclosed_targets();

                    for (uint8_t i = 0; i < p_cnt; i++) {
                        base_map[p_list[i]] = bak_map[i];
                    }

                    bomb_metric_valid[nbp] = 1;
                    bomb_metric_cache[nbp] = new_metric;
                }

                if (new_metric < initial_metric || new_metric == 255 || allow_any_wall) {
                    if (detonate_pos) *detonate_pos = nbp;
                    if ((uint32_t)out_cnt + 1 >= MAX_MOVES) return NO_NODE;
                    if (pp_cnt >= PUSH_POOL) return NO_NODE;
                    ppool[pp_cnt] = (PNode){PUSH_ST((uint8_t)bp, nbp), ni, (uint16_t)(node->depth + 1), d, app};
                    return pp_cnt++;
                }
            } else {
                uint8_t ncan = canonical_player(bp, nbp, occ);
                uint16_t nst = PUSH_ST(ncan, nbp);
                if (PSVIS_GET(nst)) continue;

                if (pp_cnt >= PUSH_POOL) return NO_NODE;
                PSVIS_SET(nst);
                ppool[pp_cnt] = (PNode){nst, ni, (uint16_t)(node->depth + 1), d, app};
                pp_cnt++;
                if (tail >= PUSH_POOL) return NO_NODE;
                qnodes[tail++] = (uint16_t)(pp_cnt - 1);
            }
        }
    }
    return NO_NODE;
}

static void solve_bombs_phase(void) {
    bomb_phase_called = 0;
    bomb_phase_progressed = 0;
    while (1) {
        uint8_t metric = get_min_dist_to_enclosed_targets();
        if (metric == 255 && any_box_can_hit_target()) {
            break;
        }

        bomb_phase_called = 1;
        if (G.n_bombs == 0) break;
        
        uint8_t progressed = 0;
        uint8_t order[MAX_BOXES];
        uint8_t order_cnt = 0;

        for (uint8_t bi = 0; bi < G.n_bombs; bi++) {
            if (!((G.bomb_alive >> bi) & 1)) continue;
            order[order_cnt++] = bi;
        }
        sort_bomb_candidates(order, order_cnt);
        
        for (uint8_t oi = 0; oi < order_cnt; oi++) {
            uint8_t bi = order[oi];
            
            uint8_t occ[MAP_SZ];
            build_occ_for_bomb(bi, occ);
            
            uint8_t detonate_pos = 0;
            uint16_t goal = bomb_push_bfs(bi, occ, &detonate_pos, 0, NULL);
            if (goal == NO_NODE) {
                goal = bomb_push_bfs(bi, occ, &detonate_pos, 1, NULL);
            }
            if (goal != NO_NODE) {
                if (reconstruct_bomb_push(goal, bi, occ, detonate_pos) == 0) {
                    progressed = 1;
                    bomb_phase_progressed = 1;
                    break;
                }
            }
        }
        
        if (!progressed) break; 
    }
}

static int8_t first_step_from_goal(uint16_t goal_ni, uint8_t bi, const uint8_t *occ, uint8_t *next_dir) {
    uint16_t *chain = chain_buf;
    uint16_t clen = 0;
    uint16_t ni = goal_ni;

    while (ppool[ni].parent != NO_NODE) {
        chain[clen++] = ni;
        ni = ppool[ni].parent;
        if (clen >= PUSH_POOL) return -1;
    }

    if (clen == 0) return -2;

    PNode *first = &ppool[chain[clen - 1]];
    uint8_t cur_player = G.player;
    uint8_t cur_box = G.box_pos[bi];

    if (bfs8(cur_player, first->push_from, cur_box, occ) == UNREACHABLE) {
        return -3;
    }

    if (first->push_from == cur_player) {
        *next_dir = PD2MD[first->push_dir];
        return 0;
    }

    /* bfs8 已写好 pp_prev/pp_dir，直接回溯首步即可。 */
    uint8_t cur = first->push_from;
    uint16_t guard = 0;
    while (pp_prev[cur] != cur_player) {
        if (pp_prev[cur] == NO_POS || guard >= MAP_SZ) return -4;
        cur = pp_prev[cur];
        guard++;
    }
    *next_dir = pp_dir[cur];
    return 0;
}

static int8_t plan_runtime_next_move(uint8_t *next_dir) {
    if (!cached_assign_ready) return -2;
    if (next_dir == NULL) return -1;

    if (G.n_bombs > 0 && count_enclosed_targets() > 0) {
        goto FORCE_FALLBACK;
    }

    memcpy(G.assign, cached_assign, sizeof(G.assign));
    compute_order(0xFFu);

    uint8_t occ[MAP_SZ];
    for (uint8_t oi = 0; oi < G.order_cnt; oi++) {
        uint8_t bi = G.order[oi];
        if (!((G.box_alive >> bi) & 1)) continue;

        build_occ_excluding(bi, occ);

        uint8_t hit = NO_TARGET;
        uint16_t goal = NO_NODE;

        if (cached_assign[bi] != NO_TARGET) {
            goal = push_bfs(bi, cached_assign[bi], occ, &hit);
            if (goal != NO_NODE && first_step_from_goal(goal, bi, occ, next_dir) == 0) {
                return 0;
            }
        }

        goal = push_bfs(bi, NO_TARGET, occ, &hit);
        if (goal != NO_NODE && first_step_from_goal(goal, bi, occ, next_dir) == 0) {
            return 0;
        }
    }

    /* 兜底：当贪心单步规划失败时，尝试一次完整求解并取首步。
       这样可显著降低复杂局面的 ret=-3 概率。 */
FORCE_FALLBACK:
    {
        SolveBackup *bak = solve_backup_push();
        if (bak == NULL) {
            return -3;
        }
        save_solve_backup(bak);

        out_cnt = 0;
        int8_t ret_full = sokoban_solve();

        if (ret_full == 0 && out_cnt > 0) {
            *next_dir = out_moves[0];
            restore_solve_backup(bak);
            solve_backup_pop();
            return 0;
        }

        restore_solve_backup(bak);
        solve_backup_pop();
    }

    return -3;
}

/* 深度优先推箱兜底：在清除顺序搜索失败时进一步尝试推箱序列。 */
static int8_t solve_dfs_push_steps(uint8_t depth, uint8_t last_pushed_box) {
    uint8_t alive = 0;
    for (uint8_t i = 0; i < G.nb; i++) {
        if ((G.box_alive >> i) & 1) alive++;
    }
    if (alive == 0) return 0;
    if (depth >= DFS_PUSH_MAX_DEPTH) return -1;

    uint8_t fp[16];
    uint16_t sig;
    state_fingerprint(fp);
    sig = fp_hash16(fp);
    if (fingerprint_in_path(depth, fp, sig)) return -1;
    memcpy(dfs_hash_path[depth], fp, 16);
    dfs_hash_sig[depth] = sig;

    compute_order(last_pushed_box);

    uint8_t *occ = occ_push_steps;
    for (uint8_t oi = 0; oi < G.order_cnt; oi++) {
        uint8_t bi = G.order[oi];
        if (!((G.box_alive >> bi) & 1)) continue;

        build_occ_excluding(bi, occ);
        uint8_t bp = G.box_pos[bi];
        uint8_t br = MROW(bp), bc = MCOL(bp);

        for (uint8_t d = 0; d < 4; d++) {
            int8_t nr = (int8_t)br + PDR[d];
            int8_t nc = (int8_t)bc + PDC[d];
            int8_t ar = (int8_t)br - PDR[d];
            int8_t ac = (int8_t)bc - PDC[d];

            if ((uint8_t)nr >= MAP_H || (uint8_t)nc >= MAP_W) continue;
            if ((uint8_t)ar >= MAP_H || (uint8_t)ac >= MAP_W) continue;

            uint8_t nbp = MPOS((uint8_t)nr, (uint8_t)nc);
            uint8_t app = MPOS((uint8_t)ar, (uint8_t)ac);

            if (base_map[nbp] & CF_WALL) continue;
            if (occ[nbp]) continue;
            if (!is_walkable(app, bp, occ)) continue;
            if (bfs8(G.player, app, bp, occ) == UNREACHABLE) continue;

            SState bak_G = G;
            uint16_t bak_out = out_cnt;
            uint8_t changed_tgt = 0;
            uint8_t changed_pos = 0;
            uint8_t old_tgt = 0;

            if (emit_path(G.player, app, bp, occ) == UNREACHABLE) {
                G = bak_G;
                out_cnt = bak_out;
                continue;
            }
            if ((uint32_t)out_cnt + 1 >= MAX_MOVES) {
                G = bak_G;
                out_cnt = bak_out;
                continue;
            }

            out_moves[out_cnt++] = PD2MD[d];
            G.player = bp;
            G.box_pos[bi] = nbp;

            uint8_t ti = target_index_at(nbp);
            if (ti != NO_TARGET && ((G.tgt_alive >> ti) & 1)) {
                G.box_alive &= (uint8_t)~(1u << bi);
                G.tgt_alive &= (uint8_t)~(1u << ti);
                old_tgt = tgt_map[nbp];
                changed_tgt = 1;
                changed_pos = nbp;
                tgt_map[nbp] = 0;
            }

            if (solve_dfs_push_steps((uint8_t)(depth + 1), bi) == 0) {
                return 0;
            }

            if (changed_tgt) {
                tgt_map[changed_pos] = old_tgt;
            }
            G = bak_G;
            out_cnt = bak_out;
        }
    }

    return -1;
}

/*-----------------------------------------------------------------------------
 * 第17节：主求解器入口
 *---------------------------------------------------------------------------*/
int8_t sokoban_solve(void) {
    int8_t final_ret = -2;
    int8_t ret;
    uint8_t assign_need_refresh = 1;

    out_cnt = 0;

    remove_initial_overlaps();

    SolveBackup *root_bak = solve_backup_push();
    if (root_bak == NULL) {
        return -6;
    }
    save_solve_backup(root_bak);

    solve_bombs_phase();

    if (!cached_assign_ready) {
        int8_t prep = compute_assignment();
        if (prep < 0) {
            memset(G.assign, 0xFF, sizeof(G.assign));
        } else {
            memcpy(cached_assign, G.assign, sizeof(cached_assign));
            cached_assign_ready = 1;
            assign_need_refresh = 0;
        }
    } else {
        memcpy(G.assign, cached_assign, sizeof(G.assign));
        assign_need_refresh = 0;
    }

    /* 静态拓扑死锁快速检查（只看墙体几何，不看动态箱子阻挡）。 */
    for (uint8_t i = 0; i < G.nb; i++) {
        if (!((G.box_alive >> i) & 1)) continue;
        uint8_t p = G.box_pos[i];
        if (target_index_at(p) != NO_TARGET) continue;
        uint8_t pm = 0;
        uint8_t r = MROW(p), c = MCOL(p);

        for (uint8_t d = 0; d < 4; d++) {
            int8_t dr = (int8_t)r + PDR[d];
            int8_t dc = (int8_t)c + PDC[d];
            int8_t ar = (int8_t)r - PDR[d];
            int8_t ac = (int8_t)c - PDC[d];
            if (!in_play((uint8_t)dr, (uint8_t)dc)) continue;
            if (!in_play((uint8_t)ar, (uint8_t)ac)) continue;
            uint8_t np = MPOS((uint8_t)dr, (uint8_t)dc);
            uint8_t ap = MPOS((uint8_t)ar, (uint8_t)ac);
            if (base_map[np] & CF_WALL) continue;
            if (base_map[ap] & CF_WALL) continue;
            pm |= (uint8_t)(1u << d);
        }
        if (pm == 0) {
            final_ret = -4;
            goto SOLVE_EXIT;
        }
    }

    while (1) {
        uint8_t alive_boxes = 0;
        for (uint8_t i = 0; i < G.nb; i++) {
            if ((G.box_alive >> i) & 1) alive_boxes++;
        }
        if (alive_boxes == 0) {
            final_ret = 0;
            goto SOLVE_EXIT;
        }

        if (assign_need_refresh) {
            ret = compute_assignment();
            if (ret < 0) {
                /* 有些图 static matching 会失败，但“先推任意目标”仍可能有解。 */
                memset(G.assign, 0xFF, sizeof(G.assign));
            } else {
                memcpy(cached_assign, G.assign, sizeof(cached_assign));
                cached_assign_ready = 1;
            }
            assign_need_refresh = 0;
            
            /* 匹配关系刷新时，重算顺序 */
            compute_order(0xFFu);
        } else if (cached_assign_ready) {
            memcpy(G.assign, cached_assign, sizeof(G.assign));
        }

        /* 每一轮都根据当前玩家和剩余箱子重新排序，避免静态顺序导致来回折返。 */
        compute_order(0xFFu);

        ret = solve_one_box();
        if (ret < 0) {
            /* 卡住时才触发一次重匹配，避免每轮都做 O(nb*nt) 次 push_bfs。 */
            ret = compute_assignment();
            if (ret < 0) {
                memset(G.assign, 0xFF, sizeof(G.assign));
            } else {
                memcpy(cached_assign, G.assign, sizeof(cached_assign));
                cached_assign_ready = 1;
            }
            compute_order(0xFFu);
            ret = solve_one_box();
        }

        if (ret < 0) {
            best_clear_out_cnt = 0xFFFFu;
            solve_dfs_clear_order_optimal(0);
            if (best_clear_out_cnt != 0xFFFFu) {
                out_cnt = best_clear_out_cnt;
                memcpy(out_moves, best_clear_out_moves, out_cnt);
                ret = 0;
            } else {
                ret = -1;
            }

            if (ret < 0) {
                dfs_nodes = 0;
                ret = solve_dfs_push_steps(0, 0xFFu);
                if (ret < 0) {
                    if (bomb_backtrack_enabled && G.n_bombs > 0) {
                        restore_solve_backup(root_bak);
                        ret = try_bomb_backtracking_from_root();
                        if (ret == 0) {
                            final_ret = 0;
                            goto SOLVE_EXIT;
                        }
                        restore_solve_backup(root_bak);
                    }
                    final_ret = -2;
                    goto SOLVE_EXIT;
                }
            }
        }
        /* 本轮有进展则继续下一轮；仅在卡住时再重匹配。 */
    /* 注意：本函数会在内部调用 sokoban_solve，污染 out_moves[] 内容。
       恢复了 out_cnt 但 out_moves 数组已被覆盖。调用方不应在 prepare 后、
       正式 solve 前读取 out_moves。若需保护，应在此加 memset(out_moves, 0, sizeof(out_moves))。 */
    }

SOLVE_EXIT:
    solve_backup_pop();
    return final_ret;
}

/*-----------------------------------------------------------------------------
 * 第17B节：动态规划接口（MCU 实时模式）
 *
 * 推荐调用顺序：
 *   1) sokoban_init(level)
 *   2) sokoban_solver_prepare()
 *   3) 每帧：sokoban_solver_update_state(...)
 *   4) 每帧：sokoban_solver_plan_next(&dir)
 *
 * 说明：
 * - prepare 阶段尽量缓存稳定的箱子-目标对应关系
 * - plan_next 每次只输出“下一步八向方向”，适合闭环控制
 *---------------------------------------------------------------------------*/
int8_t sokoban_solver_prepare(void) {
    SState bak_G = G;
    uint16_t bak_out = out_cnt;

    memcpy(prep_bak_tgt_map, tgt_map, MAP_SZ);
    memset(cached_assign, 0xFF, sizeof(cached_assign));
    cached_assign_ready = 0;
    record_solution_assign = 1;

    int8_t ret = compute_assignment();
    if (ret == 0) {
        memcpy(cached_assign, G.assign, sizeof(cached_assign));
        cached_assign_ready = 1;
    } else {
        record_solution_assign = 1;
        ret = sokoban_solve();
        record_solution_assign = 0;
        if (ret == 0) {
            cached_assign_ready = 1;
        }
    }
    record_solution_assign = 0;

    G = bak_G;
    memcpy(tgt_map, prep_bak_tgt_map, MAP_SZ);
    out_cnt = bak_out;
    /* 注意：本函数会在内部调用 sokoban_solve，污染 out_moves[] 内容。
       恢复了 out_cnt 但 out_moves 数组已被覆盖。调用方不应在 prepare 后、
       正式 solve 前读取 out_moves。若需保护，应在此加 memset(out_moves, 0, sizeof(out_moves))。 */
    return ret;
}

static void apply_target_alive_mask(uint8_t tgt_alive_mask) {
    G.tgt_alive = 0;
    memset(tgt_map, 0, MAP_SZ);

    for (uint8_t i = 0; i < G.nt; i++) {
        if ((tgt_alive_mask >> i) & 1u) {
            G.tgt_alive |= (uint8_t)(1u << i);
            tgt_map[G.tgt_pos[i]] = (uint8_t)(i + 1);
        }
    }
}

void sokoban_solver_update_state_ex(const uint8_t *box_pos, uint8_t box_count,
                                    uint8_t player_pos, uint8_t tgt_alive_mask) {
    G.nb = (box_count > MAX_BOXES) ? MAX_BOXES : box_count;
    G.box_alive = 0;
    for (uint8_t i = 0; i < G.nb; i++) {
        G.box_pos[i] = box_pos[i];
        G.box_alive |= (uint8_t)(1u << i);
    }
    apply_target_alive_mask(tgt_alive_mask);

    /* 保险：若调用方误上报“箱子在目标上”，按规则二者立即消失。 */
    for (uint8_t bi = 0; bi < G.nb; bi++) {
        if (!((G.box_alive >> bi) & 1u)) continue;
        uint8_t bp = G.box_pos[bi];
        uint8_t ti = target_index_at(bp);
        if (ti != NO_TARGET && ((G.tgt_alive >> ti) & 1u)) {
            G.box_alive &= (uint8_t)~(1u << bi);
            G.tgt_alive &= (uint8_t)~(1u << ti);
            tgt_map[bp] = 0;
        }
    }

    G.player = player_pos;
}

void sokoban_solver_update_state_with_bombs(const uint8_t *box_pos, uint8_t box_count,
                                            const uint8_t *bomb_pos, uint8_t bomb_count,
                                            uint8_t player_pos, uint8_t tgt_alive_mask) {
    sokoban_solver_update_state_ex(box_pos, box_count, player_pos, tgt_alive_mask);
    
    G.n_bombs = (bomb_count > MAX_BOXES) ? MAX_BOXES : bomb_count;
    G.bomb_alive = 0;
    for (uint8_t i = 0; i < G.n_bombs; i++) {
        G.bomb_pos[i] = bomb_pos[i];
        G.bomb_alive |= (uint8_t)(1u << i);
    }
}

void sokoban_notify_bomb_exploded(uint8_t explosion_pos) {
    uint8_t r = MROW(explosion_pos), c = MCOL(explosion_pos);
    for (int8_t dr = -1; dr <= 1; dr++) {
        for (int8_t dc = -1; dc <= 1; dc++) {
            uint8_t er = (uint8_t)((int8_t)r + dr);
            uint8_t ec = (uint8_t)((int8_t)c + dc);
            if (er > 0 && er < MAP_H - 1 && ec > 0 && ec < MAP_W - 1) {
                uint8_t ep = MPOS(er, ec);
                base_map[ep] &= (uint8_t)~CF_WALL;
            }
        }
    }
    rebuild_step8_wall_ok();
    rebuild_corner_deadlock_map();
}

void sokoban_solver_update_state(const uint8_t *box_pos, uint8_t box_count, uint8_t player_pos) {
    /* 兼容旧接口：沿用当前内部目标存活位图，不更新目标状态。
       语义：仅更新箱子和玩家位置，目标状态由上层通过 sokoban_init 初始化后不再变化。
       新代码应使用 sokoban_solver_update_state_ex(box_pos, box_count, player_pos, tgt_alive_mask)
       来传递实时目标消失信息（传感器闭环）。 */
    sokoban_solver_update_state_ex(box_pos, box_count, player_pos, G.tgt_alive);
}

/* 返回 0 表示成功写出下一步方向（0..7）。
   执行完该步后，调用方应使用最新传感器状态再次 update_state。 */
int8_t sokoban_solver_plan_next(uint8_t *next_dir) {
    return plan_runtime_next_move(next_dir);
}

/* 向后兼容旧接口，便于平滑迁移旧工程调用代码。 */
int8_t sokoban_prepare_global_assignment(void) {
    return sokoban_solver_prepare();
}

void sokoban_set_runtime_state(const uint8_t *box_pos, uint8_t box_count, uint8_t player_pos) {
    sokoban_solver_update_state(box_pos, box_count, player_pos);
}

int8_t sokoban_plan_next_move(uint8_t *next_dir) {
    return sokoban_solver_plan_next(next_dir);
}

int8_t sokoban_solver_solve_once(void) {
    int8_t ret = sokoban_solver_prepare();
    if (ret != 0) {
        return ret;
    }
    return sokoban_solve();
}

/*-----------------------------------------------------------------------------
 * 第18节：初始化
 *---------------------------------------------------------------------------*/
void sokoban_init(const uint8_t *level_data) {
    memset(base_map, 0, MAP_SZ);
    memset(tgt_map, 0, MAP_SZ);
    memset(&G, 0, sizeof(G));
    out_cnt = 0;
    cached_assign_ready = 0;
    memset(cached_assign, 0xFF, sizeof(cached_assign));
    bomb_phase_called = 0;
    bomb_phase_progressed = 0;
    last_bomb_detonate_pos = NO_POS;
    bomb_det_count = 0;
    memset(bomb_det_history, NO_POS, sizeof(bomb_det_history));
    solution_uses_bomb = 0;

    for (uint8_t r = 0; r < MAP_H; r++) {
        for (uint8_t c = 0; c < MAP_W; c++) {
            uint8_t p = MPOS(r, c);
            uint8_t cell = level_data[p];

            /* 最外圈强制视为墙，防止越界推理。 */
            if (r == 0 || r == MAP_H - 1 || c == 0 || c == MAP_W - 1) {
                base_map[p] = CF_WALL;
                continue;
            }

            switch (cell) {
                case LD_WALL:
                    base_map[p] = CF_WALL;
                    break;

                case LD_TARGET:
                    base_map[p] = CF_TARGET;
                    if (G.nt < MAX_BOXES) {
                        G.tgt_pos[G.nt] = p;
                        G.tgt_alive |= (uint8_t)(1u << G.nt);
                        tgt_map[p] = (uint8_t)(G.nt + 1);
                        G.nt++;
                    }
                    break;

                case LD_BOX:
                    if (G.nb < MAX_BOXES) {
                        G.box_pos[G.nb] = p;
                        G.box_alive |= (uint8_t)(1u << G.nb);
                        G.nb++;
                    }
                    break;

                case LD_PLAYER:
                    G.player = p;
                    break;

                case LD_BOX_TGT:
                    base_map[p] = CF_TARGET;
                    if (G.nt < MAX_BOXES) {
                        G.tgt_pos[G.nt] = p;
                        G.tgt_alive |= (uint8_t)(1u << G.nt);
                        tgt_map[p] = (uint8_t)(G.nt + 1);
                        G.nt++;
                    }
                    if (G.nb < MAX_BOXES) {
                        G.box_pos[G.nb] = p;
                        G.box_alive |= (uint8_t)(1u << G.nb);
                        G.nb++;
                    }
                    break;

                case LD_BOMB:
                    if (G.n_bombs < MAX_BOXES) {
                        G.bomb_pos[G.n_bombs] = p;
                        G.bomb_alive |= (uint8_t)(1u << G.n_bombs);
                        G.n_bombs++;
                    }
                    break;

                default:
                    break;
            }
        }
    }

    rebuild_step8_wall_ok();
    rebuild_corner_deadlock_map();

    /* 初始清理：箱子在目标上则立即消失。 */
    remove_initial_overlaps();
}

/*-----------------------------------------------------------------------------
 * 第19节：结果查询接口
 *---------------------------------------------------------------------------*/
uint16_t sokoban_get_move_count(void) {
    return out_cnt;
}

uint8_t sokoban_get_move(uint16_t index) {
    if (index >= out_cnt) return 0xFF;
    return out_moves[index];
}

uint8_t sokoban_get_bomb_phase_called(void) {
    return bomb_phase_called;
}

uint8_t sokoban_get_bomb_phase_progressed(void) {
    return bomb_phase_progressed;
}

uint8_t sokoban_get_last_bomb_detonate_pos(void) {
    return last_bomb_detonate_pos;
}

uint8_t sokoban_get_solution_uses_bomb(void) {
    return solution_uses_bomb;
}

uint8_t sokoban_get_bomb_det_count(void) {
    return bomb_det_count;
}

uint8_t sokoban_get_bomb_det_pos(uint8_t idx) {
    return (idx < bomb_det_count) ? bomb_det_history[idx] : 0xFFu;
}

/*-----------------------------------------------------------------------------
 * 第20节：可选示例（仅演示调用流程）
 *---------------------------------------------------------------------------*/
/*
void example_usage(void) {
    static const uint8_t level[MAP_SZ] = {
        // 16 x 12 bytes
    };

    sokoban_init(level);
    int8_t ret = sokoban_solve();
    if (ret == 0) {
        for (uint16_t i = 0; i < sokoban_get_move_count(); i++) {
            uint8_t d = sokoban_get_move(i);
            hardware_move(d);
        }
    }
}
*/
/* =============================================================
 * 新增：外部访问接口 & 强制匹配接口
 * 以下内容追加到 sokoban_solver.c 文件末尾
 * 文件其余部分保持不变
 * ============================================================= */

/* 强制设定缓存匹配（任务2/3图案识别后调用）
 * 调用后 sokoban_solve() 将跳过 compute_assignment，直接使用此匹配。
 * 必须在 sokoban_init() 之后、sokoban_solve() 之前调用。
 */
void sokoban_force_assignment(const uint8_t *assign, uint8_t nb) {
    uint8_t i;
    for (i = 0u; i < nb && i < MAX_BOXES; i++) {
        cached_assign[i] = assign[i];
    }
    cached_assign_ready = 1u;
}

/* 地图/状态只读查询接口 */
uint8_t sokoban_map_is_wall(uint8_t pos) {
    if (pos >= MAP_SZ) return 1u;
    return (base_map[pos] & CF_WALL) ? 1u : 0u;
}
uint8_t sokoban_get_nb(void)             { return G.nb; }
uint8_t sokoban_get_nt(void)             { return G.nt; }
uint8_t sokoban_get_box_pos(uint8_t bi)  { return (bi < G.nb) ? G.box_pos[bi] : 0xFFu; }
uint8_t sokoban_get_tgt_pos(uint8_t ti)  { return (ti < G.nt) ? G.tgt_pos[ti] : 0xFFu; }
uint8_t sokoban_get_n_bombs(void)        { return G.n_bombs; }
uint8_t sokoban_get_bomb_pos(uint8_t bi) { return (bi < G.n_bombs) ? G.bomb_pos[bi] : 0xFFu; }
uint8_t sokoban_get_player_pos(void)     { return G.player; }

/* 仅执行炸弹阶段（不含推箱求解）。
 * 调用前必须先 sokoban_init(level)。
 * 返回炸弹阶段产生的移动步数（0 = 无需炸弹）。
 * 调用后可用 sokoban_get_move() 取出移动序列，
 * 用 sokoban_get_last_bomb_detonate_pos() 取爆炸位置。 */
uint16_t sokoban_solve_bombs_only(void) {
    out_cnt = 0;
    remove_initial_overlaps();
    solve_bombs_phase();
    return out_cnt;
}

/* ================================================================
 * 扫描寻路支持
 * ================================================================ */
int8_t sokoban_plan_player_path(uint8_t start_pos, uint8_t end_pos) {
    if (start_pos == end_pos) {
        out_cnt = 0;
        return 0;
    }
    uint8_t occ[MAP_SZ] = {0};
    for(uint8_t i = 0; i < G.nb; i++) {
        if(G.box_pos[i] != NO_POS) occ[G.box_pos[i]] = 1;
    }
    out_cnt = 0;
    uint16_t len = emit_path(start_pos, end_pos, NO_POS, occ);
    if(len == UNREACHABLE) return -1;
    return 0;
}