#include "zf_common_headfile.h"
#include "sokoban_solver.h"

// Local fallback for removed realtime adapter module.
// Keeps UART3 map/tracking pipeline compilable when adapter sources are absent.
#ifndef SOKOBAN_RT_OK
#define SOKOBAN_RT_OK               (0)
#define SOKOBAN_RT_ERR_ARG          (-1)
#define SOKOBAN_RT_ERR_NOT_READY    (-2)

static int8_t uart_local_rt_init_from_map_cells(const uint8_t *map_cells)
{
    return (map_cells == NULL) ? SOKOBAN_RT_ERR_ARG : SOKOBAN_RT_OK;
}

static void uart_local_rt_reset(void)
{
}

static int8_t uart_local_rt_update_from_tracking_px(int16_t player_x,
                                                    int16_t player_y,
                                                    const int16_t box_xy[8][2],
                                                    uint8_t box_count)
{
    (void)box_xy;
    (void)box_count;
    if(player_x < 0 || player_y < 0)
    {
        return SOKOBAN_RT_ERR_NOT_READY;
    }
    return SOKOBAN_RT_OK;
}

static int8_t uart_local_rt_plan_next(uint8_t *next_dir)
{
    (void)next_dir;
    return SOKOBAN_RT_ERR_NOT_READY;
}

static int8_t uart_local_compute_full_plan_from_pixels(uint16_t player_x_px,
                                                       uint16_t player_y_px,
                                                       const uint16_t *box_xy_px,
                                                       uint8_t box_count)
{
    (void)player_x_px;
    (void)player_y_px;
    (void)box_xy_px;
    (void)box_count;
    return -1;
}

#define SokobanRtAdapter_InitFromMapCells      uart_local_rt_init_from_map_cells
#define SokobanRtAdapter_Reset                 uart_local_rt_reset
#define SokobanRtAdapter_UpdateFromTrackingPx  uart_local_rt_update_from_tracking_px
#define SokobanRtAdapter_PlanNext              uart_local_rt_plan_next
#define XiangziSolver_ComputeFullPlanFromPixels uart_local_compute_full_plan_from_pixels
#endif

/* ================================================================
 * UART1 / UART2：已移除（当前仅使用 UART3 对接 OpenMV）
 * ================================================================ */



// UART3 map protocol:
// [0x2D, 0x01, target_cnt, tx,ty..., wall_cnt, wx,wy..., [box_cnt, bx,by...], 0x5B]
// box segment is optional for backward compatibility.
uint8 rx_data3 = 0;

#define UART3_FRAME_MAX_LEN 220u
#define U3_MAP_W 16u
#define U3_MAP_H 12u
#define PLAN_SEG_MAX 64u
#define U3_ROI_W 130u
#define U3_ROI_H 90u
#define U3_CELL_W_PX 10u
#define U3_CELL_H_PX 10u
#define U3_CELL_W_CM 20.0f
#define U3_CELL_H_CM 20.0f
#define U3_FIELD_INNER_X_MIN_CM 20.0f
#define U3_FIELD_INNER_X_MAX_CM 300.0f
#define U3_FIELD_INNER_Y_MIN_CM 20.0f
#define U3_FIELD_INNER_Y_MAX_CM 220.0f

extern volatile uint32_t pit_ch2_10ms_tick;

volatile uint8_t sokoban_uart_phase = 0u;
volatile uint8_t sokoban_map_received = 0u;
volatile uint8_t sokoban_map_dirty = 0u;
volatile uint8_t sokoban_map_complete = 0u;
volatile uint8_t sokoban_track_dirty = 0u;
volatile uint8_t sokoban_track_received = 0u;
volatile uint8_t sokoban_map_target_count = 0u;
volatile uint8_t sokoban_map_wall_count = 0u;
volatile uint8_t sokoban_map_box_count = 0u;
volatile uint8_t sokoban_map_tnt_count = 0u;

static uint8_t u3_frame_buf[UART3_FRAME_MAX_LEN];
static uint8_t u3_frame_len = 0u;
static uint8_t u3_in_frame = 0u;
static uint8_t u3_expected_len = 0u;
static uint8_t sokoban_map_cells[12][16];
static uint8_t sokoban_map_box_rc[8][2];
static int16_t track_player_x = -1;
static int16_t track_player_y = -1;
static int16_t track_box_xy[8][2];
static volatile uint32_t sokoban_last_track_rx_tick_10ms = 0u;
static uint8_t plan_computed = 0u;
static uint8_t plan_seg_dir[PLAN_SEG_MAX];
static uint8_t plan_seg_len[PLAN_SEG_MAX];
static uint16_t plan_seg_count = 0u;
static uint32_t plan_elapsed_us = 0u;
static int8_t plan_solver_ret = 0;
static uint8_t rt_adapter_map_ready = 0u;
static int8_t rt_adapter_last_status = SOKOBAN_RT_ERR_NOT_READY;

static uint8_t u3_min_u8(uint8_t a, uint8_t b)
{
    return (a < b) ? a : b;
}

static uint8_t get_tracking_box_count(void)
{
    uint8_t n = sokoban_map_box_count;
    if(n == 0u)
    {
        n = sokoban_map_target_count;
    }
    return u3_min_u8(n, 8u);
}

static uint8_t u3_is_cell_blocked(uint8_t r, uint8_t c)
{
    uint8_t i = 0u;

    if(r >= U3_MAP_H || c >= U3_MAP_W)
    {
        return 1u;
    }
    if(sokoban_map_cells[r][c] == 1u)
    {
        return 1u;
    }
    for(i = 0u; i < sokoban_map_box_count; i++)
    {
        if(sokoban_map_box_rc[i][0] == r && sokoban_map_box_rc[i][1] == c)
        {
            return 1u;
        }
    }
    return 0u;
}

static uint8_t u3_open_neighbor_score(uint8_t r, uint8_t c)
{
    int8_t dr = 0;
    int8_t dc = 0;
    uint8_t score = 0u;

    for(dr = -1; dr <= 1; dr++)
    {
        for(dc = -1; dc <= 1; dc++)
        {
            uint8_t nr = (uint8_t)((int16_t)r + dr);
            uint8_t nc = (uint8_t)((int16_t)c + dc);
            if(dr == 0 && dc == 0)
            {
                continue;
            }
            if((int16_t)r + dr < 0 || (int16_t)r + dr >= (int16_t)U3_MAP_H ||
               (int16_t)c + dc < 0 || (int16_t)c + dc >= (int16_t)U3_MAP_W)
            {
                continue;
            }
            if(!u3_is_cell_blocked(nr, nc))
            {
                score++;
            }
        }
    }

    return score;
}

static uint8_t map_xy_to_row(uint8_t y, uint8_t zero_based)
{
    if(zero_based)
    {
        if(y >= U3_MAP_H) return 0xFFu;
        return (uint8_t)(U3_MAP_H - 1u - y);
    }
    if(y < 1u || y > U3_MAP_H) return 0xFFu;
    return (uint8_t)(U3_MAP_H - y);
}

static uint8_t map_xy_to_col(uint8_t x, uint8_t zero_based)
{
    if(zero_based)
    {
        if(x >= U3_MAP_W) return 0xFFu;
        return x;
    }
    if(x < 1u || x > U3_MAP_W) return 0xFFu;
    return (uint8_t)(x - 1u);
}


static uint8_t map_has_complete_border_walls(void)
{
    uint8_t r = 0u;
    uint8_t c = 0u;

    for(c = 0u; c < U3_MAP_W; c++)
    {
        if(sokoban_map_cells[0u][c] != 1u) return 0u;
        if(sokoban_map_cells[U3_MAP_H - 1u][c] != 1u) return 0u;
    }
    for(r = 0u; r < U3_MAP_H; r++)
    {
        if(sokoban_map_cells[r][0u] != 1u) return 0u;
        if(sokoban_map_cells[r][U3_MAP_W - 1u] != 1u) return 0u;
    }
    return 1u;
}

static void map_fill_with_implicit_border_walls(void)
{
    uint8_t r = 0u;
    uint8_t c = 0u;

    memset(sokoban_map_cells, 0, sizeof(sokoban_map_cells));
    for(c = 0u; c < U3_MAP_W; c++)
    {
        sokoban_map_cells[0u][c] = 1u;
        sokoban_map_cells[U3_MAP_H - 1u][c] = 1u;
    }
    for(r = 0u; r < U3_MAP_H; r++)
    {
        sokoban_map_cells[r][0u] = 1u;
        sokoban_map_cells[r][U3_MAP_W - 1u] = 1u;
    }
}

static void clear_tracking_cache(void)
{
    uint8_t i = 0u;
    track_player_x = -1;
    track_player_y = -1;
    sokoban_last_track_rx_tick_10ms = 0u;
    for(i = 0u; i < 8u; i++)
    {
        track_box_xy[i][0] = -1;
        track_box_xy[i][1] = -1;
    }
}

static void clear_plan_cache(void)
{
    plan_computed = 0u;
    plan_seg_count = 0u;
    plan_elapsed_us = 0u;
    plan_solver_ret = 0;
}

static void clear_map_box_cache(void)
{
    uint8_t i;
    sokoban_map_box_count = 0u;
    for(i = 0u; i < 8u; i++)
    {
        sokoban_map_box_rc[i][0] = 0xFFu;
        sokoban_map_box_rc[i][1] = 0xFFu;
    }
}

static void uart3_reject_map_frame(void)
{
    // Mark frame as received-but-invalid so mode logic can fail fast.
    sokoban_map_received = 1u;
    sokoban_map_complete = 0u;
    sokoban_map_dirty = 1u;
    clear_tracking_cache();
    sokoban_track_received = 0u;
    sokoban_track_dirty = 0u;
    uart_write_byte(UART_3, 0xA7); // map invalid/incomplete
    sokoban_uart_phase = 1u;
}

static void uart3_decode_map_frame(const uint8_t *f, uint8_t len)
{
    uint16_t idx = 0u;
    uint8_t target_count = 0u;
    uint8_t wall_count = 0u;
    uint8_t box_count = 0u;
    uint8_t tnt_count = 0u;
    uint16_t wall_count_idx = 0u;
    uint16_t boxes_idx = 0u;
    uint16_t tnt_idx = 0u;
    uint8_t i = 0u;
    uint8_t zero_based = 0u;
    uint8_t accepted_targets = 0u;
    uint8_t accepted_walls = 0u;
    uint8_t accepted_boxes = 0u;
    uint8_t accepted_tnts = 0u;

    if(len < 5u)
    {
        uart3_reject_map_frame();
        return;
    }
    if(f[1] != 0x01)
    {
        uart3_reject_map_frame();
        return;
    }
    map_fill_with_implicit_border_walls();
    clear_map_box_cache();

    /* 解析段偏移：targets → walls → boxes → tnts → 0x5B */
    target_count = f[2u];
    wall_count_idx = 3u + (uint16_t)target_count * 2u;
    if(wall_count_idx >= (uint16_t)(len - 1u))
    {
        uart3_reject_map_frame();
        return;
    }
    wall_count = f[wall_count_idx];
    boxes_idx = wall_count_idx + 1u + (uint16_t)wall_count * 2u;
    if(boxes_idx >= (uint16_t)(len - 1u))
    {
        uart3_reject_map_frame();
        return;
    }
    box_count = f[boxes_idx];
    tnt_idx = boxes_idx + 1u + (uint16_t)box_count * 2u;
    if(tnt_idx >= (uint16_t)(len - 1u))
    {
        /* 无 TNT 段（兼容旧协议） */
        tnt_count = 0u;
    }
    else
    {
        tnt_count = f[tnt_idx];
        /* 验证总长度 */
        if(tnt_idx + 1u + (uint16_t)tnt_count * 2u != (uint16_t)(len - 1u))
        {
            uart3_reject_map_frame();
            return;
        }
    }

    /* Auto-detect basis: if any coordinate equals 0, treat payload as 0-based. */
    idx = 3u;
    for(i = 0u; i < target_count && !zero_based; i++)
    {
        if(f[idx] == 0u || f[idx + 1u] == 0u) zero_based = 1u;
        idx += 2u;
    }
    idx = (uint16_t)(wall_count_idx + 1u);
    for(i = 0u; i < wall_count && !zero_based; i++)
    {
        if(f[idx] == 0u || f[idx + 1u] == 0u) zero_based = 1u;
        idx += 2u;
    }
    idx = (uint16_t)(boxes_idx + 1u);
    for(i = 0u; i < box_count && !zero_based; i++)
    {
        if(f[idx] == 0u || f[idx + 1u] == 0u) zero_based = 1u;
        idx += 2u;
    }

    idx = 3u;
    for(i = 0u; i < target_count; i++)
    {
        uint8_t x = f[idx++];
        uint8_t y = f[idx++];
        uint8_t r = map_xy_to_row(y, zero_based);
        uint8_t c = map_xy_to_col(x, zero_based);
        if(r != 0xFFu && c != 0xFFu)
        {
            sokoban_map_cells[r][c] = 2u;
            accepted_targets++;
        }
    }

    idx = (uint16_t)(wall_count_idx + 1u);
    for(i = 0u; i < wall_count; i++)
    {
        uint8_t x = f[idx++];
        uint8_t y = f[idx++];
        uint8_t r = map_xy_to_row(y, zero_based);
        uint8_t c = map_xy_to_col(x, zero_based);
        if(r != 0xFFu && c != 0xFFu)
        {
            sokoban_map_cells[r][c] = 1u;
            accepted_walls++;
        }
    }

    idx = (uint16_t)(boxes_idx + 1u);
    for(i = 0u; i < box_count; i++)
    {
        uint8_t x = f[idx++];
        uint8_t y = f[idx++];
        uint8_t r = map_xy_to_row(y, zero_based);
        uint8_t c = map_xy_to_col(x, zero_based);
        if(r != 0xFFu && c != 0xFFu && sokoban_map_cells[r][c] != 1u)
        {
            if(accepted_boxes < 8u)
            {
                sokoban_map_box_rc[accepted_boxes][0] = r;
                sokoban_map_box_rc[accepted_boxes][1] = c;
                accepted_boxes++;
            }
        }
    }

    /* 解析 TNTs (cell value = 4) */
    if(tnt_count > 0u)
    {
        idx = (uint16_t)(tnt_idx + 1u);
        for(i = 0u; i < tnt_count; i++)
        {
            uint8_t x = f[idx++];
            uint8_t y = f[idx++];
            uint8_t r = map_xy_to_row(y, zero_based);
            uint8_t c = map_xy_to_col(x, zero_based);
            if(r != 0xFFu && c != 0xFFu && sokoban_map_cells[r][c] != 1u)
            {
                sokoban_map_cells[r][c] = 4u;
                accepted_tnts++;
            }
        }
    }

    sokoban_map_target_count = accepted_targets;
    sokoban_map_wall_count = accepted_walls;
    sokoban_map_box_count = accepted_boxes;
    sokoban_map_tnt_count = accepted_tnts;
    sokoban_map_complete = (uint8_t)((accepted_targets > 0u) && map_has_complete_border_walls());
    sokoban_map_received = 1u;
    sokoban_map_dirty = 1u;
    clear_tracking_cache();
    sokoban_track_received = 0u;
    sokoban_track_dirty = 0u;

    if(sokoban_map_complete)
    {
        rt_adapter_last_status = SokobanRtAdapter_InitFromMapCells(&sokoban_map_cells[0][0]);
        rt_adapter_map_ready = (uint8_t)(rt_adapter_last_status == SOKOBAN_RT_OK);
        uart_write_byte(UART_3, 0xA6); // map complete
        uart_write_byte(UART_3, 0x6A); // start realtime tracking
        sokoban_uart_phase = 3u;
    }
    else
    {
        uart_write_byte(UART_3, 0xA7); // map invalid/incomplete
        sokoban_uart_phase = 1u;
    }
}

static void uart3_decode_tracking_frame(const uint8_t *f, uint8_t len)
{
    uint8_t i = 0u;
    uint8_t box_count = 0u;
    uint8_t expected_len = 0u;
    uint8_t checksum = 0u;
    uint16_t px_cm, py_cm;
    uint8_t data_end;

    if(f[1] != 0x02) return;
    if(!sokoban_map_complete) return;
    if(len < 4u) return;

    /* 自描述协议：f[2] = box_count
     * [0x2D][0x02][box_cnt] + player(4B) + boxes(4B each) + [xor][0x5B] */
    box_count = f[2];
    if(box_count > 8u) return;
    expected_len = (uint8_t)(3u + 4u + box_count * 4u + 1u + 1u);
    if(len != expected_len) return;

    /* XOR checksum: f[1]..f[data_end-1], compare to f[data_end] */
    data_end = (uint8_t)(len - 2u);
    for(i = 1u; i < data_end; i++)
    {
        checksum ^= f[i];
    }
    if(checksum != f[data_end]) return;

    /* Player: uint16 LE at f[3..6], 0xFFFF = not detected */
    px_cm = (uint16_t)f[3] | ((uint16_t)f[4] << 8);
    py_cm = (uint16_t)f[5] | ((uint16_t)f[6] << 8);
    if(px_cm == 0xFFFFu || py_cm == 0xFFFFu)
    {
        track_player_x = -1;
        track_player_y = -1;
    }
    else
    {
        track_player_x = (int16_t)px_cm;
        track_player_y = (int16_t)py_cm;
    }

    /* Boxes: uint16 LE pairs starting at f[7] */
    for(i = 0u; i < box_count; i++)
    {
        uint8_t base = (uint8_t)(7u + i * 4u);
        uint16_t bx = (uint16_t)f[base] | ((uint16_t)f[(uint8_t)(base+1u)] << 8);
        uint16_t by = (uint16_t)f[(uint8_t)(base+2u)] | ((uint16_t)f[(uint8_t)(base+3u)] << 8);
        if(bx == 0xFFFFu || by == 0xFFFFu)
        {
            track_box_xy[i][0] = -1;
            track_box_xy[i][1] = -1;
        }
        else
        {
            track_box_xy[i][0] = (int16_t)bx;
            track_box_xy[i][1] = (int16_t)by;
        }
    }

    sokoban_last_track_rx_tick_10ms = pit_ch2_10ms_tick;
    sokoban_track_received = 1u;
    sokoban_track_dirty = 1u;
}

static void uart3_dispatch_frame(const uint8_t *f, uint8_t len)
{
    if(len < 3u) return;
    if(f[0] != 0x2D || f[len - 1u] != 0x5B) return;

    switch(f[1])
    {
        case 0x01:
            uart3_decode_map_frame(f, len);
            break;
        case 0x02:
            uart3_decode_tracking_frame(f, len);
            break;
        default:
            break;
    }
}

void SokobanUart_RequestMap(void)
{
    sokoban_uart_phase = 1u;
    sokoban_map_received = 0u;
    sokoban_map_dirty = 0u;
    sokoban_map_complete = 0u;
    sokoban_track_received = 0u;
    sokoban_track_dirty = 0u;
    clear_tracking_cache();
    clear_plan_cache();
    rt_adapter_map_ready = 0u;
    rt_adapter_last_status = SOKOBAN_RT_ERR_NOT_READY;
    SokobanRtAdapter_Reset();
    uart_write_byte(UART_3, 0xA5);
}

int8_t SokobanUart_GetPlayerFieldCm(float *out_x_cm, float *out_y_cm)
{
    if(out_x_cm == NULL || out_y_cm == NULL)
    {
        return -1;
    }
    if(!sokoban_track_received)
    {
        return -2;
    }
    if(track_player_x < 0 || track_player_y < 0)
    {
        return -3;
    }

    /* 新协议：track_player_x/y 已经是 cm 单位，无需转换 */
    *out_x_cm = (float)track_player_x;
    *out_y_cm = (float)track_player_y;
    return 0;
}

unsigned int SokobanUart_GetLastTrackRxTick10ms(void)
{
    return (unsigned int)sokoban_last_track_rx_tick_10ms;
}

int8_t SokobanUart_SelectBestStartPoint(uint8_t prefer_x,
                                        uint8_t prefer_y,
                                        uint8_t *out_x,
                                        uint8_t *out_y)
{
    uint8_t pref_r = 0u;
    uint8_t pref_c = 0u;
    uint8_t radius = 0u;
    uint8_t max_radius = 0u;
    uint8_t best_x = 0u;
    uint8_t best_y = 0u;
    uint8_t best_score = 0u;
    uint8_t found = 0u;

    if(out_x == NULL || out_y == NULL)
    {
        return -1;
    }
    if(!sokoban_map_complete)
    {
        return -2;
    }
    if(prefer_x < 1u || prefer_x > U3_MAP_W || prefer_y < 1u || prefer_y > U3_MAP_H)
    {
        return -3;
    }

    pref_c = (uint8_t)(prefer_x - 1u);
    pref_r = (uint8_t)(U3_MAP_H - prefer_y);
    max_radius = (uint8_t)(U3_MAP_W + U3_MAP_H);

    for(radius = 0u; radius <= max_radius; radius++)
    {
        uint8_t c = 0u;
        uint8_t r = 0u;

        found = 0u;
        best_score = 0u;

        for(r = 1u; r < (uint8_t)(U3_MAP_H - 1u); r++)
        {
            for(c = 1u; c < (uint8_t)(U3_MAP_W - 1u); c++)
            {
                uint8_t dist = 0u;
                uint8_t score = 0u;

                if(u3_is_cell_blocked(r, c))
                {
                    continue;
                }

                dist = (uint8_t)((r > pref_r) ? (r - pref_r) : (pref_r - r));
                dist = (uint8_t)(dist + ((c > pref_c) ? (c - pref_c) : (pref_c - c)));
                if(dist != radius)
                {
                    continue;
                }

                score = u3_open_neighbor_score(r, c);
                if(!found || score > best_score)
                {
                    best_score = score;
                    best_x = (uint8_t)(c + 1u);
                    best_y = (uint8_t)(U3_MAP_H - r);
                    found = 1u;
                }
            }
        }

        if(found)
        {
            *out_x = best_x;
            *out_y = best_y;
            return 0;
        }
    }

    return -4;
}

int8_t SokobanUart_BuildLevelFromMap(uint8_t *level,
                                     uint8_t player_x,
                                     uint8_t player_y,
                                     uint8_t *out_box_cnt,
                                     uint8_t *out_target_cnt,
                                     uint8_t *out_wall_cnt,
                                     uint8_t *out_player_row,
                                     uint8_t *out_player_col)
{
    uint8_t r = 0u;
    uint8_t c = 0u;
    uint8_t tgt_cnt = 0u;
    uint8_t wall_cnt = 0u;
    uint8_t box_cnt = 0u;
    uint8_t pr = 0u;
    uint8_t pc = 0u;

    if(level == NULL)
    {
        return -1;
    }
    if(!sokoban_map_complete)
    {
        return -2;
    }
    if(player_x < 1u || player_x > U3_MAP_W || player_y < 1u || player_y > U3_MAP_H)
    {
        return -3;
    }

    memset(level, SOKOBAN_LD_EMPTY, SOKOBAN_MAP_SIZE);
    for(r = 0u; r < U3_MAP_H; r++)
    {
        for(c = 0u; c < U3_MAP_W; c++)
        {
            uint8_t p = (uint8_t)(r * U3_MAP_W + c);
            uint8_t cell = sokoban_map_cells[r][c];
            if(cell == 1u)
            {
                level[p] = SOKOBAN_LD_WALL;
                wall_cnt++;
            }
            else if(cell == 2u)
            {
                level[p] = SOKOBAN_LD_TARGET;
                tgt_cnt++;
            }
            else if(cell == 4u)
            {
                level[p] = SOKOBAN_LD_BOMB;
            }
            else
            {
                level[p] = SOKOBAN_LD_EMPTY;
            }
        }
    }

    pr = (uint8_t)(U3_MAP_H - player_y);
    pc = (uint8_t)(player_x - 1u);

    for(r = 0u; r < sokoban_map_box_count; r++)
    {
        uint8_t br = sokoban_map_box_rc[r][0];
        uint8_t bc = sokoban_map_box_rc[r][1];
        uint8_t p = (uint8_t)(br * U3_MAP_W + bc);
        if(br >= U3_MAP_H || bc >= U3_MAP_W) continue;
        if(level[p] == SOKOBAN_LD_WALL) continue;
        if(level[p] == SOKOBAN_LD_TARGET)
        {
            level[p] = SOKOBAN_LD_BOX_TGT;
        }
        else
        {
            level[p] = SOKOBAN_LD_BOX;
        }
        box_cnt++;
    }

    if(level[pr * U3_MAP_W + pc] == SOKOBAN_LD_WALL)
    {
        return -4;
    }
    level[pr * U3_MAP_W + pc] = SOKOBAN_LD_PLAYER;

    if(out_box_cnt) *out_box_cnt = box_cnt;
    if(out_target_cnt) *out_target_cnt = tgt_cnt;
    if(out_wall_cnt) *out_wall_cnt = wall_cnt;
    if(out_player_row) *out_player_row = pr;
    if(out_player_col) *out_player_col = pc;

    return 0;
}

void SokobanUart_DrawMapOnIps200(uint16 x0, uint16 y0)
{
    uint8_t r = 0u;
    uint8_t c = 0u;
    uint8_t i = 0u;
    char line[U3_MAP_W + 1u];

    if(!sokoban_map_received)
    {
        ips200_show_string(x0, y0, "Map: waiting...");
        return;
    }

    ips200_set_font(IPS200_6X8_FONT);
    ips200_show_string(x0, y0, "MAP16x12 # T B");
    ips200_show_string(x0, (uint16)(y0 + 100u), "OK:");
    ips200_show_uint((uint16)(x0 + 18u), (uint16)(y0 + 100u), (sokoban_map_complete ? 1u : 0u), 1u);

    for(r = 0u; r < U3_MAP_H; r++)
    {
        for(c = 0u; c < U3_MAP_W; c++)
        {
            uint8_t v = sokoban_map_cells[r][c];
            if(v == 1u) line[c] = '#';
            else if(v == 2u) line[c] = 'T';
            else if(v == 4u) line[c] = '*';
            else line[c] = '.';
        }
        for(i = 0u; i < sokoban_map_box_count; i++)
        {
            if(sokoban_map_box_rc[i][0] == r && sokoban_map_box_rc[i][1] < U3_MAP_W)
            {
                line[sokoban_map_box_rc[i][1]] = 'B';
            }
        }
        line[U3_MAP_W] = '\0';
        ips200_show_string(x0, (uint16)(y0 + 10u + r * 8u), line);
    }

    sokoban_map_dirty = 0u;
}

void SokobanUart_DrawTrackingOnIps200(uint16 x0, uint16 y0)
{
    uint8_t i = 0u;
    uint8_t box_count = get_tracking_box_count();

    ips200_set_font(IPS200_6X8_FONT);
    ips200_show_string(x0, y0, "Track(cm)       ");

    ips200_show_string(x0, (uint16)(y0 + 10u), "P:");
    ips200_show_float((uint16)(x0 + 14u), (uint16)(y0 + 10u), (float)track_player_x, 6u, 1u);
    ips200_show_string((uint16)(x0 + 62u), (uint16)(y0 + 10u), ",");
    ips200_show_float((uint16)(x0 + 68u), (uint16)(y0 + 10u), (float)track_player_y, 6u, 1u);

    for(i = 0u; i < box_count; i++)
    {
        uint16_t y = (uint16)(y0 + 20u + i * 10u);
        if(y > 232u)
        {
            break;
        }

        ips200_show_string(x0, y, "B");
        ips200_show_int((uint16)(x0 + 8u), y, i, 1u);
        ips200_show_string((uint16)(x0 + 18u), y, ":");
        ips200_show_float((uint16)(x0 + 24u), y, (float)track_box_xy[i][0], 6u, 1u);
        ips200_show_string((uint16)(x0 + 72u), y, ",");
        ips200_show_float((uint16)(x0 + 78u), y, (float)track_box_xy[i][1], 6u, 1u);
    }

    sokoban_track_dirty = 0u;
}

int8_t SokobanUart_AdapterTick(uint8_t *next_dir)
{
    uint8_t box_count = get_tracking_box_count();
    int8_t ret = 0;

    if(next_dir == NULL)
    {
        return SOKOBAN_RT_ERR_ARG;
    }

    if(!sokoban_map_complete)
    {
        rt_adapter_last_status = SOKOBAN_RT_ERR_NOT_READY;
        return rt_adapter_last_status;
    }

    if(!rt_adapter_map_ready)
    {
        rt_adapter_last_status = SokobanRtAdapter_InitFromMapCells(&sokoban_map_cells[0][0]);
        rt_adapter_map_ready = (uint8_t)(rt_adapter_last_status == SOKOBAN_RT_OK);
        if(!rt_adapter_map_ready)
        {
            return rt_adapter_last_status;
        }
    }

    if(!sokoban_track_received)
    {
        rt_adapter_last_status = SOKOBAN_RT_ERR_NOT_READY;
        return rt_adapter_last_status;
    }

    ret = SokobanRtAdapter_UpdateFromTrackingPx(track_player_x, track_player_y, track_box_xy, box_count);
    if(ret != SOKOBAN_RT_OK)
    {
        rt_adapter_last_status = ret;
        return ret;
    }

    ret = SokobanRtAdapter_PlanNext(next_dir);
    rt_adapter_last_status = ret;
    return ret;
}

int8_t SokobanUart_GetLastAdapterStatus(void)
{
    return rt_adapter_last_status;
}

void SokobanUart_ComputeAndDrawPlanOnce(uint16 x0, uint16 y0)
{
    uint16_t i = 0u;
    uint16_t move_count = 0u;
    uint8_t box_count = 0u;
    uint16_t box_xy_cm[16];
    uint8_t seg_idx = 0u;
    uint8_t cur_dir = 0xFFu;
    uint8_t cur_len = 0u;
    uint16_t row_y = 0u;
    int8_t ret = 0;

    if(plan_computed)
    {
        ips200_set_font(IPS200_6X8_FONT);
        ips200_show_string(x0, y0, "Plan cached");
        ips200_show_string(x0, (uint16)(y0 + 10u), "Moves:");
        for(i = 0u; i < plan_seg_count && i < 12u; i++)
        {
            uint16_t yy = (uint16)(y0 + 20u + i * 8u);
            ips200_show_int(x0, yy, plan_seg_dir[i], 1u);
            ips200_show_string((uint16)(x0 + 8u), yy, " ");
            ips200_show_int((uint16)(x0 + 14u), yy, plan_seg_len[i], 3u);
        }
        return;
    }

    if(!sokoban_map_complete || !sokoban_track_received)
    {
        ips200_set_font(IPS200_6X8_FONT);
        ips200_show_string(x0, y0, "Waiting path data...");
        return;
    }

    box_count = u3_min_u8(sokoban_map_target_count, 8u);
    if(sokoban_map_box_count > 0u)
    {
        box_count = get_tracking_box_count();
    }
    if(track_player_x < 0 || track_player_y < 0)
    {
        ips200_set_font(IPS200_6X8_FONT);
        ips200_show_string(x0, y0, "Player lost, skip plan");
        return;
    }

    for(i = 0u; i < box_count; i++)
    {
        if(track_box_xy[i][0] < 0 || track_box_xy[i][1] < 0)
        {
            ips200_set_font(IPS200_6X8_FONT);
            ips200_show_string(x0, y0, "Box lost, skip plan");
            return;
        }
        box_xy_cm[i * 2u + 0u] = (uint16_t)track_box_xy[i][0];
        box_xy_cm[i * 2u + 1u] = (uint16_t)track_box_xy[i][1];
    }

    timer_clear(GPT_TIM_1);
    timer_start(GPT_TIM_1);
    ret = XiangziSolver_ComputeFullPlanFromPixels((uint16_t)track_player_x, (uint16_t)track_player_y, box_xy_cm, box_count);
    plan_elapsed_us = timer_get(GPT_TIM_1);
    timer_stop(GPT_TIM_1);
    plan_solver_ret = ret;

    ips200_set_font(IPS200_6X8_FONT);
    if(ret != 0)
    {
        ips200_show_string(x0, y0, "Plan failed");
        ips200_show_string(x0, (uint16)(y0 + 10u), "ret:");
        ips200_show_int((uint16)(x0 + 26u), (uint16)(y0 + 10u), plan_solver_ret, 3u);
        return;
    }

    move_count = sokoban_get_move_count();
    if(move_count == 0u)
    {
        ips200_show_string(x0, y0, "No moves");
        return;
    }

    cur_dir = sokoban_get_move(0u);
    cur_len = 1u;
    for(i = 1u; i < move_count && seg_idx < PLAN_SEG_MAX; i++)
    {
        uint8_t d = sokoban_get_move(i);
        if(d == cur_dir)
        {
            cur_len++;
        }
        else
        {
            plan_seg_dir[seg_idx] = cur_dir;
            plan_seg_len[seg_idx] = cur_len;
            seg_idx++;
            cur_dir = d;
            cur_len = 1u;
        }
    }
    if(seg_idx < PLAN_SEG_MAX)
    {
        plan_seg_dir[seg_idx] = cur_dir;
        plan_seg_len[seg_idx] = cur_len;
        seg_idx++;
    }
    plan_seg_count = seg_idx;

    ips200_show_string(x0, y0, "Plan segments");
    ips200_show_string(x0, (uint16)(y0 + 10u), "Cost(us):");
    ips200_show_uint((uint16)(x0 + 54u), (uint16)(y0 + 10u), plan_elapsed_us, 8u);

    row_y = (uint16)(y0 + 20u);
    for(i = 0u; i < plan_seg_count && row_y < 236u; i++)
    {
        ips200_show_string(x0, row_y, "d:");
        ips200_show_int((uint16)(x0 + 16u), row_y, plan_seg_dir[i], 1u);
        ips200_show_string((uint16)(x0 + 26u), row_y, " len:");
        ips200_show_int((uint16)(x0 + 58u), row_y, plan_seg_len[i], 3u);
        row_y = (uint16)(row_y + 8u);
    }

    plan_computed = 1u;
}

// 串口中断接收函数
void uart3_rx_interrupt_new_handler(void)
{ 
    // 查询接收一个字节，若有数据则存入 rx_data3
    if(uart_query_byte(UART_3, &rx_data3))
    {
        uart3_rx_art(rx_data3);
    }
}

// UART3 parser:
// - 0x01 map frame: end-delimited by 0x5B.
// - 0x02 tracking frame: fixed-length packet to avoid payload collisions
//   when x/y equals 0x2D or 0x5B.
void uart3_rx_art(uint8 data)
{
    if(!u3_in_frame)
    {
        if(data != 0x2D)
        {
            return;
        }

        u3_in_frame = 1u;
        u3_frame_len = 0u;
        u3_expected_len = 0u;
        u3_frame_buf[u3_frame_len++] = data;
        return;
    }

    if(u3_frame_len >= UART3_FRAME_MAX_LEN)
    {
        u3_in_frame = 0u;
        u3_frame_len = 0u;
        u3_expected_len = 0u;
        return;
    }

    u3_frame_buf[u3_frame_len++] = data;

    if(u3_frame_len == 3u && u3_frame_buf[1] == 0x02u && sokoban_map_complete)
    {
        uint8_t bc = u3_frame_buf[2];
        if(bc <= 8u)
        {
            u3_expected_len = (uint8_t)(3u + 4u + bc * 4u + 1u + 1u);
        }
    }

    if(u3_expected_len > 0u)
    {
        if(u3_frame_len == u3_expected_len)
        {
            if(u3_frame_buf[u3_frame_len - 1u] == 0x5Bu)
            {
                uart3_dispatch_frame(u3_frame_buf, u3_frame_len);
            }
            u3_in_frame = 0u;
            u3_frame_len = 0u;
            u3_expected_len = 0u;
        }
        else if(u3_frame_len > u3_expected_len)
        {
            u3_in_frame = 0u;
            u3_frame_len = 0u;
            u3_expected_len = 0u;
        }
        return;
    }

    if(data == 0x5B)
    {
        uart3_dispatch_frame(u3_frame_buf, u3_frame_len);
        u3_in_frame = 0u;
        u3_frame_len = 0u;
        u3_expected_len = 0u;
    }
}


